// Péndulo invertido rotatorio (tipo Furuta) — firmware ESP32.
//
// Estructura:
//   - ISR de temporizador (motor.cpp): genera los pulsos STEP/DIR del A4988 a partir de la velocidad.
//   - Tarea FreeRTOS "control" (este archivo): lazo a 200 Hz con vTaskDelayUntil. Lee el encoder (PCNT),
//     cuenta pasos, corre swing-up / PID / LQR, integra u → velocidad del brazo y aplica la seguridad.
//   - loop() de Arduino: lee comandos por Serial e imprime la telemetría (cola entre tareas, sin
//     bloquear nunca el lazo de control).
//
// Convenciones (ver modelado/README.md): θ = brazo, positivo antihorario visto desde arriba;
// α = péndulo desde la vertical hacia arriba, positivo hacia donde apunta +θ; u = θ̈ [rad/s²].
//
// Puesta en marcha: encender con el brazo en la posición "home" (θ = 0, centrado) y el péndulo colgando
// en reposo (α = π). El motor arranca deshabilitado; el comando 'g' inicia el swing-up.
//
// TODO (pendiente): interfaz web WiFi para ajustar las ganancias. Idea: servidor HTTP asíncrono
//   (ESPAsyncWebServer) en una tarea aparte, con sliders de Kp/Ki/Kd y botones g/x/h, que escriba
//   en g_pid y g_usaLQR igual que hoy hace el comando Serial. Ver simulacion/firmware-experimental/README.md.

#include <Arduino.h>

#include "config.h"
#include "controlador.h"
#include "encoder.h"
#include "motor.h"

static_assert(sim::FS == 200.0f, "El periodo de la tarea (5 ms) está fijado para 200 Hz");

namespace {

enum class Modo : uint8_t { ESPERA, SWINGUP, BALANCEO, FALLO };
enum class Falla : uint8_t { NINGUNA, CAIDA, LIMITE_BRAZO, SIN_CAPTURA };

const char* nombreModo(Modo m) {
    switch (m) {
        case Modo::ESPERA: return "ESPERA";
        case Modo::SWINGUP: return "SWINGUP";
        case Modo::BALANCEO: return "BALANCEO";
        default: return "FALLO";
    }
}

const char* nombreFalla(Falla f) {
    switch (f) {
        case Falla::CAIDA: return "caida (|alfa| > 20 grados)";
        case Falla::LIMITE_BRAZO: return "limite del brazo (+-180 grados)";
        case Falla::SIN_CAPTURA: return "swing-up sin captura (tiempo agotado)";
        default: return "ninguna";
    }
}

struct Muestra {
    uint32_t t_ms;
    uint8_t modo;
    float alfa, alfad, theta, thetad, u, f_pasos;
};

QueueHandle_t g_cola = nullptr;           // lazo de control → loop() (telemetría)

// Compartido entre tareas (escrituras de 32 bits o menos: atómicas en el ESP32)
volatile Modo g_modo = Modo::ESPERA;
volatile Falla g_falla = Falla::NINGUNA;
volatile char g_comando = 0;              // loop() → lazo: 'g' (iniciar), 'x' (paro), 'h' (home)
volatile bool g_usaLQR = false;           // controlador de balanceo: false = PID, true = LQR
volatile uint32_t g_sobretiempos = 0;     // veces que el lazo tardó más que su periodo

ctrl::PID g_pid;                          // ganancias ajustables por Serial

// Estado interno del lazo (solo lo toca la tarea de control)
float g_v = 0.0f;                         // velocidad del brazo comandada [rad/s] (integral de u)
float g_alfaTotal = PI_F;                 // ángulo del péndulo sin envolver [rad] (colgando = π)
float g_alfad = 0.0f;                     // α̇ filtrada [rad/s]
uint32_t g_tick = 0;
uint32_t g_tickInicio = 0;

void apagar(Modo nuevo, Falla falla) {
    motor::velocidad(0.0f);
    motor::habilitar(false);
    g_v = 0.0f;
    g_falla = falla;
    g_modo = nuevo;
}

void atenderComando(char c, const ctrl::Estado& x) {
    const Modo modo = g_modo;
    const bool quieto = (modo == Modo::ESPERA || modo == Modo::FALLO);
    switch (c) {
        case 'x':                                     // paro manual: siempre disponible
            apagar(Modo::ESPERA, Falla::NINGUNA);
            break;
        case 'h':                                     // home: declara θ = 0 y α = π (colgando, en reposo)
            if (quieto) {
                encoder::cero();
                motor::cero();
                g_alfaTotal = PI_F;
                g_alfad = 0.0f;
                g_v = 0.0f;
            }
            break;
        case 'g':                                     // iniciar
            if (quieto && fabsf(x.theta) < sim::THETA_LIMITE) {
                g_pid.reiniciar();
                g_v = 0.0f;
                g_falla = Falla::NINGUNA;
                g_tickInicio = g_tick;
                motor::habilitar(true);
                // Si el péndulo ya está casi vertical (sostenido a mano) se salta el swing-up
                g_modo = (fabsf(x.alfa) < sim::ALFA_SEGURIDAD) ? Modo::BALANCEO : Modo::SWINGUP;
            }
            break;
        default:
            break;
    }
}

// Un paso del lazo de control (se llama cada 5 ms)
void pasoControl() {
    const uint32_t inicio_us = micros();
    ++g_tick;

    // --- Medición y estimación ---
    const float alfaTotal = PI_F + encoder::cuentas() * RAD_POR_CUENTA;
    const float derivada = (alfaTotal - g_alfaTotal) / sim::TS;
    g_alfaTotal = alfaTotal;
    const float beta = N_EST * sim::TS / (1.0f + N_EST * sim::TS);
    g_alfad += beta * (derivada - g_alfad);
    const ctrl::Estado x{motor::pasos() * RAD_POR_PASO, g_v, ctrl::envolver(alfaTotal), g_alfad};

    const char c = g_comando;
    if (c != 0) {
        g_comando = 0;
        atenderComando(c, x);
    }

    // --- Seguridad (siempre antes de calcular el control) ---
    Modo modo = g_modo;
    if (modo == Modo::SWINGUP || modo == Modo::BALANCEO) {
        if (fabsf(x.theta) > sim::THETA_LIMITE) {
            apagar(Modo::FALLO, Falla::LIMITE_BRAZO);
        } else if (modo == Modo::BALANCEO && fabsf(x.alfa) > sim::ALFA_SEGURIDAD) {
            apagar(Modo::FALLO, Falla::CAIDA);        // el corte por α solo aplica en balanceo
        }
        modo = g_modo;
    }

    // --- Control ---
    float u = 0.0f;
    if (modo == Modo::SWINGUP) {
        if (ctrl::capturado(x)) {                     // el LQR ya puede atrapar: pasar a balanceo
            g_modo = modo = Modo::BALANCEO;
            g_pid.reiniciar();
        } else if ((g_tick - g_tickInicio) * sim::TS > SW_TIMEOUT_S) {
            apagar(Modo::FALLO, Falla::SIN_CAPTURA);
            modo = g_modo;
        } else {
            u = ctrl::swingup(x);
        }
    }
    if (modo == Modo::BALANCEO) {
        u = g_usaLQR ? ctrl::lqr(x) : g_pid.calcular(x);
    }

    // --- Actuación: u (aceleración) se integra a velocidad y de ahí a frecuencia de pasos ---
    if (modo == Modo::SWINGUP || modo == Modo::BALANCEO) {
        u = ctrl::limitarU(u, g_v);
        g_v += u * sim::TS;
        if (g_v > sim::W_MAX) g_v = sim::W_MAX;
        if (g_v < -sim::W_MAX) g_v = -sim::W_MAX;
        motor::velocidad(g_v);
    } else {
        u = 0.0f;
    }

    // --- Telemetría (decimada; en ESPERA solo 5 Hz para no saturar el puerto) ---
    const bool enMarcha = (modo == Modo::SWINGUP || modo == Modo::BALANCEO);
    if ((enMarcha && g_tick % TELEMETRIA_DIV == 0) || g_tick % static_cast<uint32_t>(sim::FS / 5) == 0) {
        const Muestra m{millis(), static_cast<uint8_t>(modo), x.alfa, x.alfad, x.theta, x.thetad, u,
                        fabsf(g_v) * PASOS_POR_VUELTA / (2.0f * PI_F)};
        xQueueSend(g_cola, &m, 0);                    // si la cola está llena se descarta (no bloquea)
    }

    if (micros() - inicio_us > static_cast<uint32_t>(sim::TS * 1e6f)) ++g_sobretiempos;
}

void tareaControl(void*) {
    TickType_t despertar = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&despertar, pdMS_TO_TICKS(5));   // 5 ms = 200 Hz (tick de FreeRTOS = 1 ms)
        pasoControl();
    }
}

// ---------------- Serial: comandos y telemetría ----------------
void imprimirEncabezado() { Serial.println("t_ms,modo,alfa_deg,alfad_rad_s,theta_deg,thetad_rad_s,u_rad_s2,f_pasos_hz"); }

void imprimirAyuda() {
    Serial.println("# Pendulo invertido rotatorio. Comandos (terminar con Enter):");
    Serial.println("#   g = iniciar (swing-up, o balanceo si el pendulo ya esta vertical)");
    Serial.println("#   x = paro (motor apagado)   h = home (theta=0, alfa=180 colgando; solo en reposo)");
    Serial.println("#   p = balanceo con PID       l = balanceo con LQR       ? = estado");
    Serial.println("#   kp <v> | ki <v> | kd <v> = ajustar ganancias del PID");
    Serial.println("# Telemetria CSV: t_ms,modo,alfa_deg,alfad_rad_s,theta_deg,thetad_rad_s,u_rad_s2,f_pasos_hz");
    Serial.println("# modo: 0=ESPERA 1=SWINGUP 2=BALANCEO 3=FALLO");
}

void imprimirEstado() {
    Serial.printf("# modo=%s falla=%s control=%s kp=%.2f ki=%.2f kd=%.2f sobretiempos=%lu\n",
                  nombreModo(g_modo), nombreFalla(g_falla), g_usaLQR ? "LQR" : "PID", g_pid.kp, g_pid.ki,
                  g_pid.kd, static_cast<unsigned long>(g_sobretiempos));
}

void procesarLinea(char* linea) {
    float valor = 0.0f;
    if (strcmp(linea, "g") == 0 || strcmp(linea, "x") == 0 || strcmp(linea, "h") == 0) {
        g_comando = linea[0];
    } else if (strcmp(linea, "p") == 0) {
        g_usaLQR = false;
        imprimirEstado();
    } else if (strcmp(linea, "l") == 0) {
        g_usaLQR = true;
        imprimirEstado();
    } else if (strcmp(linea, "?") == 0) {
        imprimirEstado();
    } else if (sscanf(linea, "kp %f", &valor) == 1) {
        g_pid.kp = valor;
        imprimirEstado();
    } else if (sscanf(linea, "ki %f", &valor) == 1) {
        g_pid.ki = valor;
        imprimirEstado();
    } else if (sscanf(linea, "kd %f", &valor) == 1) {
        g_pid.kd = valor;
        imprimirEstado();
    } else {
        Serial.println("# comando desconocido");
    }
}

void leerSerial() {
    static char buffer[48];
    static size_t n = 0;
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());
        if (ch == '\n' || ch == '\r') {
            buffer[n] = '\0';
            if (n > 0) procesarLinea(buffer);
            n = 0;
        } else if (n < sizeof(buffer) - 1) {
            buffer[n++] = ch;
        }
    }
}

void imprimirTelemetria() {
    Muestra m;
    while (xQueueReceive(g_cola, &m, 0) == pdTRUE) {
        Serial.printf("%lu,%u,%.2f,%.2f,%.2f,%.3f,%.2f,%.0f\n", static_cast<unsigned long>(m.t_ms), m.modo,
                      m.alfa * 180.0f / PI_F, m.alfad, m.theta * 180.0f / PI_F, m.thetad, m.u, m.f_pasos);
    }
}

void avisarCambioDeModo() {
    static Modo previo = Modo::ESPERA;
    const Modo actual = g_modo;
    if (actual == previo) return;
    Serial.printf("# modo: %s\n", nombreModo(actual));
    if (actual == Modo::FALLO) Serial.printf("# FALLA: %s -> motor apagado\n", nombreFalla(g_falla));
    if (actual == Modo::SWINGUP || actual == Modo::BALANCEO) {
        if (previo == Modo::ESPERA || previo == Modo::FALLO) imprimirEncabezado();
    }
    previo = actual;
}

}  // namespace

void setup() {
    motor::iniciar();                  // lo primero: el motor queda deshabilitado
    Serial.begin(SERIAL_BAUD);
    encoder::iniciar();
    g_cola = xQueueCreate(64, sizeof(Muestra));
    imprimirAyuda();
    imprimirEstado();
    xTaskCreatePinnedToCore(tareaControl, "control", 4096, nullptr, 5, nullptr, 1);
}

void loop() {
    leerSerial();
    imprimirTelemetria();
    avisarCambioDeModo();
    vTaskDelay(pdMS_TO_TICKS(1));
}
