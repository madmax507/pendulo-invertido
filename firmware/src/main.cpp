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
// Interfaz web (web.cpp): el ESP32 crea la red WiFi "Pendulo-ESP32"; desde el celular se abre
// http://192.168.4.1 para ver la gráfica en vivo, iniciar/parar, ajustar el PID y lanzar la
// auto-sintonía (autosintonia.cpp). Ambas interfaces (Serial y web) usan las funciones de app.h.

#include <Arduino.h>
#include <Preferences.h>

#include "app.h"
#include "autosintonia.h"
#include "config.h"
#include "controlador.h"
#include "encoder.h"
#include "motor.h"

static_assert(sim::FS == 200.0f, "El periodo de la tarea (5 ms) está fijado para 200 Hz");

namespace {

enum class Modo : uint8_t { ESPERA, SWINGUP, BALANCEO, FALLO, PRUEBA };
enum class Falla : uint8_t { NINGUNA, CAIDA, LIMITE_BRAZO, SIN_CAPTURA };

const char* nombreModo(Modo m) {
    switch (m) {
        case Modo::ESPERA: return "ESPERA";
        case Modo::SWINGUP: return "SWINGUP";
        case Modo::BALANCEO: return "BALANCEO";
        case Modo::PRUEBA: return "PRUEBA";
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

using Muestra = app::Muestra;

QueueHandle_t g_cola = nullptr;           // lazo de control → loop() (telemetría)

// Historial circular para la interfaz web (50 Hz, ~10 s)
constexpr uint32_t HIST = 512;
Muestra g_hist[HIST];
uint32_t g_histTotal = 0;                 // muestras escritas desde el arranque
portMUX_TYPE g_histMux = portMUX_INITIALIZER_UNLOCKED;

// Compartido entre tareas (escrituras de 32 bits o menos: atómicas en el ESP32)
volatile Modo g_modo = Modo::ESPERA;
volatile Falla g_falla = Falla::NINGUNA;
volatile char g_comando = 0;              // loop() → lazo: 'g' (iniciar), 'x' (paro), 'h' (home)
// Controlador de balanceo. REF (por defecto) = algoritmo del proyecto de referencia (salida en
// velocidad, ganancias en grados); PID = PID en aceleración de la simulación; LQR = de la simulación.
enum Control : uint8_t { CTRL_REF = 0, CTRL_PID = 1, CTRL_LQR = 2 };
volatile uint8_t g_control = CTRL_REF;
volatile uint32_t g_sobretiempos = 0;     // veces que el lazo tardó más que su periodo

ctrl::PID g_pid;                          // ganancias ajustables por Serial / web
ctrl::PIDRef g_ref;                       // ídem para el modo REF (incluye bias)
float g_intTheta = 0.0f;                  // ∫θ para el centrado del brazo en modo REF
volatile bool g_invEnc = false;           // sentido del encoder invertido (se cambia desde la web, sin reprogramar)
uint32_t g_tickPrueba = 0;                // inicio de la prueba de motor
autosint::Sintonizador g_auto;            // auto-sintonía del PID (corre dentro del lazo de control)
uint32_t g_empujon = 0;                   // ticks que faltan del empujón de prueba
float g_empujonSigno = 1.0f;              // alterna el sentido en cada empujón
bool g_eventoPendiente = false;           // marcar la próxima muestra de telemetría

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

// Ganancias del controlador activo (REF o PID) como arreglo, para la auto-sintonía y la web
void leerGanancias(float g[3]) {
    if (g_control == CTRL_REF) {
        g[0] = g_ref.kp; g[1] = g_ref.ki; g[2] = g_ref.kd;
    } else {
        g[0] = g_pid.kp; g[1] = g_pid.ki; g[2] = g_pid.kd;
    }
}
void ponerGanancias(const float g[3]) {
    if (g_control == CTRL_REF) {
        g_ref.kp = g[0]; g_ref.ki = g[1]; g_ref.kd = g[2];
    } else {
        g_pid.kp = g[0]; g_pid.ki = g[1]; g_pid.kd = g[2];
    }
}
void reiniciarControl() {
    g_pid.reiniciar();
    g_ref.reiniciar();
    g_intTheta = 0.0f;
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
                reiniciarControl();
                g_v = 0.0f;
                g_falla = Falla::NINGUNA;
                g_tickInicio = g_tick;
                motor::habilitar(true);
                // Si el péndulo ya está casi vertical (sostenido a mano) se salta el swing-up
                g_modo = (fabsf(x.alfa) < sim::ALFA_SEGURIDAD) ? Modo::BALANCEO : Modo::SWINGUP;
            }
            break;
        case 'a':                                     // auto-sintonía: solo mientras ya balancea
            if (modo == Modo::BALANCEO && !g_auto.activo() && g_control != CTRL_LQR) {
                float g[3];
                leerGanancias(g);
                g_auto.iniciar(sim::TS, g[0], g[1], g[2]);
            }
            break;
        case 't':                                     // prueba de motor: +30°, pausa, vuelve
            if (quieto) {
                g_v = 0.0f;
                g_falla = Falla::NINGUNA;
                g_tickPrueba = g_tick;
                motor::habilitar(true);
                g_modo = Modo::PRUEBA;
            }
            break;
        case 'k':                                     // empujón de prueba (respuesta comparable)
            if (modo == Modo::BALANCEO && !g_auto.activo() && g_empujon == 0) {
                g_empujon = static_cast<uint32_t>(EMPUJON_T / sim::TS + 0.5f);
                g_empujonSigno = -g_empujonSigno;
                g_eventoPendiente = true;
            }
            break;
        case 'b':                                     // detener la auto-sintonía (quedan las mejores)
            if (g_auto.activo()) {
                float g[3];
                g_auto.abortar("detenida por el usuario", g);
                ponerGanancias(g);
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
    const float alfaTotal = PI_F + (g_invEnc ? -1.0f : 1.0f) * encoder::cuentas() * RAD_POR_CUENTA;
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
    if (modo == Modo::SWINGUP || modo == Modo::BALANCEO || modo == Modo::PRUEBA) {
        if (fabsf(x.theta) > sim::THETA_LIMITE) {
            apagar(Modo::FALLO, Falla::LIMITE_BRAZO);
        } else if (modo == Modo::BALANCEO && fabsf(x.alfa) > sim::ALFA_SEGURIDAD) {
            apagar(Modo::FALLO, Falla::CAIDA);        // el corte por α solo aplica en balanceo
        }
        modo = g_modo;
    }

    // --- Auto-sintonía: si el péndulo dejó de balancear con PID, se cancela con las mejores ganancias ---
    // (la auto-sintonía guarda a qué controlador pertenecen las ganancias: si se cambia, se cancela)
    static uint8_t controlAuto = CTRL_REF;
    if (!g_auto.activo()) controlAuto = g_control;
    if (g_auto.activo() && (modo != Modo::BALANCEO || g_control != controlAuto)) {
        float g[3];
        const uint8_t actual = g_control;
        g_control = controlAuto;                       // devolver las ganancias al controlador correcto
        g_auto.abortar(actual != controlAuto ? "cancelada: se cambió de controlador"
                                             : "cancelada: el péndulo cayó o se detuvo (quedan las mejores ganancias)", g);
        ponerGanancias(g);
        g_control = actual;
    }

    // --- Control ---
    float u = 0.0f;
    if (modo == Modo::SWINGUP) {
        if (ctrl::capturado(x)) {                     // el LQR ya puede atrapar: pasar a balanceo
            g_modo = modo = Modo::BALANCEO;
            reiniciarControl();
        } else if ((g_tick - g_tickInicio) * sim::TS > SW_TIMEOUT_S) {
            apagar(Modo::FALLO, Falla::SIN_CAPTURA);
            modo = g_modo;
        } else {
            u = ctrl::swingup(x);
        }
    }
    if (modo == Modo::BALANCEO) {
        const uint8_t control = g_control;
        if (g_auto.activo() && control != CTRL_LQR) {
            float g[3];
            leerGanancias(g);
            g_auto.paso(x.alfa, x.alfad, g);
            ponerGanancias(g);
        }
        const bool empujando = g_empujon > 0;
        if (empujando) --g_empujon;
        if (control == CTRL_LQR) {
            u = ctrl::lqr(x);
            if (empujando) u += g_empujonSigno * EMPUJON_U;
        } else if (control == CTRL_PID) {
            // PID sobre α + centrado suave del brazo (sin él, el brazo deriva hasta el límite; ver config.h)
            u = g_pid.calcular(x) + PID_KTH * x.theta + PID_KTHD * x.thetad;
            if (empujando) u += g_empujonSigno * EMPUJON_U;
        } else {
            // REF: move_deg por ciclo → velocidad objetivo del brazo (como stepper.move() de la referencia).
            // Se sigue con el mismo límite de aceleración que el resto (su stepper usa 60000 pasos/s² ≈ 118 rad/s²).
            g_intTheta += x.theta * sim::TS;
            float vObj = g_ref.calcular(x) * (PI_F / 180.0f) * sim::FS;
            vObj += REF_KTH * x.theta + REF_KTHI * g_intTheta;     // centrado del brazo (ver config.h)
            if (empujando) vObj += g_empujonSigno * EMPUJON_U * EMPUJON_T;   // empujón = golpe de velocidad
            u = (vObj - g_v) / sim::TS;
        }
    } else {
        g_empujon = 0;
    }

    if (modo == Modo::PRUEBA) {
        // Prueba de motor: +1 rad/s durante 0.5 s (≈ +29°, sentido +θ), pausa, vuelve y se apaga
        const float t = (g_tick - g_tickPrueba) * sim::TS;
        const float vObj = (t < 0.5f) ? 1.0f : (t < 1.0f ? 0.0f : (t < 1.5f ? -1.0f : 0.0f));
        u = (vObj - g_v) / sim::TS;
        if (t > 2.2f) {
            apagar(Modo::ESPERA, Falla::NINGUNA);
            modo = g_modo;
        }
    }

    // --- Actuación: u (aceleración) se integra a velocidad y de ahí a frecuencia de pasos ---
    if (modo == Modo::SWINGUP || modo == Modo::BALANCEO || modo == Modo::PRUEBA) {
        u = ctrl::limitarU(u, g_v);
        g_v += u * sim::TS;
        if (g_v > sim::W_MAX) g_v = sim::W_MAX;
        if (g_v < -sim::W_MAX) g_v = -sim::W_MAX;
        motor::velocidad(g_v);
    } else {
        u = 0.0f;
    }

    // --- Telemetría (decimada; en ESPERA solo 5 Hz para no saturar el puerto) ---
    const bool enMarcha = (modo == Modo::SWINGUP || modo == Modo::BALANCEO || modo == Modo::PRUEBA);
    if (g_tick % TELEMETRIA_DIV == 0) {
        const Muestra m{static_cast<uint32_t>(millis()), static_cast<uint8_t>(modo),
                        static_cast<uint8_t>(g_eventoPendiente ? 1 : 0), x.alfa, x.alfad, x.theta, x.thetad, u,
                        fabsf(g_v) * PASOS_POR_VUELTA / (2.0f * PI_F)};
        g_eventoPendiente = false;
        portENTER_CRITICAL(&g_histMux);               // historial para la web: siempre a 50 Hz
        g_hist[g_histTotal % HIST] = m;
        ++g_histTotal;
        portEXIT_CRITICAL(&g_histMux);
        if (enMarcha || g_tick % static_cast<uint32_t>(sim::FS / 5) == 0) {
            xQueueSend(g_cola, &m, 0);                // Serial; si la cola está llena se descarta
        }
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
    Serial.println("#   r = control REF (proyecto de referencia, por defecto)   p = PID   l = LQR   ? = estado");
    Serial.println("#   kp <v> | ki <v> | kd <v> | bias <v> = ganancias del control activo (bias solo REF)");
    Serial.println("#   a = auto-sintonia del PID (con el pendulo balanceando)   b = detenerla");
    Serial.println("#   d = ganancias por defecto   s = guardar ganancias en la flash (motor parado)");
    Serial.println("#   k = empujon de prueba (en balanceo)   t = prueba de motor   i = invertir sentido del encoder");
    Serial.printf("# Web: red WiFi \"%s\" (clave %s) -> %s\n", WIFI_NOMBRE, WIFI_CLAVE, web::direccion());
    Serial.println("# Telemetria CSV: t_ms,modo,alfa_deg,alfad_rad_s,theta_deg,thetad_rad_s,u_rad_s2,f_pasos_hz");
    Serial.println("# modo: 0=ESPERA 1=SWINGUP 2=BALANCEO 3=FALLO");
}

void imprimirEstado() {
    static const char* const NOMBRES[] = {"REF", "PID", "LQR"};
    float g[3];
    leerGanancias(g);
    Serial.printf("# modo=%s falla=%s control=%s kp=%.4g ki=%.4g kd=%.4g bias=%.3g encoder=%s sobretiempos=%lu\n",
                  nombreModo(g_modo), nombreFalla(g_falla), NOMBRES[g_control], g[0], g[1], g[2], g_ref.bias,
                  g_invEnc ? "invertido" : "normal", static_cast<unsigned long>(g_sobretiempos));
}

void procesarLinea(char* linea) {
    float valor = 0.0f;
    if (strcmp(linea, "g") == 0 || strcmp(linea, "x") == 0 || strcmp(linea, "h") == 0 ||
        strcmp(linea, "a") == 0 || strcmp(linea, "b") == 0 || strcmp(linea, "k") == 0) {
        app::comando(linea[0]);
    } else if (strcmp(linea, "t") == 0) {
        app::comando('t');
    } else if (strcmp(linea, "i") == 0) {
        Serial.println(app::invertirEncoder() ? "# sentido del encoder invertido (guardado)" : "# primero pulsa x (paro)");
        imprimirEstado();
    } else if (strcmp(linea, "d") == 0) {
        app::gananciasPorDefecto();
        imprimirEstado();
    } else if (strcmp(linea, "r") == 0) {
        app::usarControl(CTRL_REF);
        imprimirEstado();
    } else if (strcmp(linea, "s") == 0) {
        Serial.println(app::guardarGanancias() ? "# ganancias guardadas" : "# primero detén el motor (x)");
    } else if (strcmp(linea, "p") == 0) {
        app::usarControl(CTRL_PID);
        imprimirEstado();
    } else if (strcmp(linea, "l") == 0) {
        app::usarControl(CTRL_LQR);
        imprimirEstado();
    } else if (strcmp(linea, "?") == 0) {
        imprimirEstado();
    } else if (sscanf(linea, "kp %f", &valor) == 1 || sscanf(linea, "ki %f", &valor) == 1 ||
               sscanf(linea, "kd %f", &valor) == 1 || sscanf(linea, "bias %f", &valor) == 1) {
        float g[3];
        leerGanancias(g);
        float bias = g_ref.bias;
        if (linea[0] == 'b') bias = valor; else g[linea[1] == 'p' ? 0 : (linea[1] == 'i' ? 1 : 2)] = valor;
        app::ganancias(g[0], g[1], g[2], bias);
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

void avisarAutosintonia() {
    static autosint::Fase previa = autosint::Fase::INACTIVO;
    const autosint::Fase actual = g_auto.fase();
    if (actual == previa) return;
    previa = actual;
    Serial.printf("# auto-sintonia: %s\n", g_auto.mensaje());
    if (actual == autosint::Fase::TERMINADO || actual == autosint::Fase::ABORTADO) imprimirEstado();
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

bool motorQuieto() { return g_modo == Modo::ESPERA || g_modo == Modo::FALLO; }

void cargarGanancias() {
    Preferences prefs;
    if (!prefs.begin("pendulo", true)) return;        // aún no hay nada guardado
    g_pid.kp = prefs.getFloat("kp", g_pid.kp);
    g_pid.ki = prefs.getFloat("ki", g_pid.ki);
    g_pid.kd = prefs.getFloat("kd", g_pid.kd);
    g_ref.kp = prefs.getFloat("rkp", g_ref.kp);
    g_ref.ki = prefs.getFloat("rki", g_ref.ki);
    g_ref.kd = prefs.getFloat("rkd", g_ref.kd);
    g_ref.bias = prefs.getFloat("rb", g_ref.bias);
    const uint8_t c = prefs.getUChar("ctrl", CTRL_REF);
    g_control = (c <= CTRL_LQR) ? c : static_cast<uint8_t>(CTRL_REF);
    g_invEnc = prefs.getBool("inv", false);
    prefs.end();
}

}  // namespace

// ---------------- app.h: lo que usan Serial y la web ----------------
namespace app {

Resumen resumen() {
    Resumen r;
    r.modo = static_cast<uint8_t>(g_modo);
    r.nombreModo = nombreModo(g_modo);
    r.falla = nombreFalla(g_falla);
    r.control = g_control;
    float g[3];
    leerGanancias(g);
    r.kp = g[0];
    r.ki = g[1];
    r.kd = g[2];
    r.bias = g_ref.bias;
    r.invEnc = g_invEnc;
    r.sobretiempos = g_sobretiempos;
    r.autoFase = static_cast<uint8_t>(g_auto.fase());
    r.autoRonda = g_auto.ronda();
    r.autoPruebas = g_auto.pruebas();
    r.autoJ0 = g_auto.jInicial();
    r.autoJ = g_auto.jMejor();
    r.autoMensaje = g_auto.mensaje();
    return r;
}

void comando(char c) { g_comando = c; }      // lo atiende el lazo de control en su próximo tick

bool invertirEncoder() {
    if (!motorQuieto()) return false;
    g_invEnc = !g_invEnc;
    Preferences prefs;                         // se guarda al momento (motor parado)
    if (prefs.begin("pendulo", false)) {
        prefs.putBool("inv", g_invEnc);
        prefs.end();
    }
    return true;
}

void usarControl(uint8_t c) {
    if (c > CTRL_LQR) return;
    if (c != g_control) {
        g_pid.reiniciar();            // el estado interno de un controlador no sirve para el otro
        g_ref.reiniciar();
    }
    g_control = c;
}

bool ganancias(float kp, float ki, float kd, float bias) {
    if (g_auto.activo()) return false;
    if (kp < 0 || ki < 0 || kd < 0) return false;
    const float g[3] = {kp, ki, kd};
    ponerGanancias(g);
    g_ref.bias = bias;
    return true;
}

void gananciasPorDefecto() {
    if (g_control == CTRL_REF) {
        ganancias(ctrl::ref::KP, ctrl::ref::KI, ctrl::ref::KD, ctrl::ref::BIAS);
    } else {
        ganancias(sim::PID_KP, sim::PID_KI, sim::PID_KD, g_ref.bias);
    }
}

bool guardarGanancias() {
    // Escribir la flash detiene la caché de ambos núcleos unos milisegundos: solo con el motor parado
    if (!motorQuieto()) return false;
    Preferences prefs;
    if (!prefs.begin("pendulo", false)) return false;
    prefs.putFloat("kp", g_pid.kp);
    prefs.putFloat("ki", g_pid.ki);
    prefs.putFloat("kd", g_pid.kd);
    prefs.putFloat("rkp", g_ref.kp);
    prefs.putFloat("rki", g_ref.ki);
    prefs.putFloat("rkd", g_ref.kd);
    prefs.putFloat("rb", g_ref.bias);
    prefs.putUChar("ctrl", g_control);
    prefs.end();
    return true;
}

uint32_t historial(uint32_t desde, Muestra* out, uint32_t max, uint32_t* copiadas) {
    portENTER_CRITICAL(&g_histMux);
    const uint32_t total = g_histTotal;
    uint32_t inicio = desde;
    if (inicio > total) inicio = 0;                    // el ESP32 se reinició: empezar de nuevo
    const uint32_t tope = (max < HIST) ? max : HIST;   // solo las más recientes que caben
    if (total - inicio > tope) inicio = total - tope;
    uint32_t n = 0;
    for (uint32_t i = inicio; i < total; ++i) out[n++] = g_hist[i % HIST];
    portEXIT_CRITICAL(&g_histMux);
    *copiadas = n;
    return total;
}

}  // namespace app

void setup() {
    motor::iniciar();                  // lo primero: el motor queda deshabilitado
    Serial.begin(SERIAL_BAUD);
    encoder::iniciar();
    cargarGanancias();                 // las guardadas con 's' o desde la web (si las hay)
    g_cola = xQueueCreate(64, sizeof(Muestra));
    web::iniciar();                    // WiFi antes del lazo: su arranque escribe en la flash
    imprimirAyuda();
    imprimirEstado();
    xTaskCreatePinnedToCore(tareaControl, "control", 4096, nullptr, 5, nullptr, 1);
}

void loop() {
    leerSerial();
    imprimirTelemetria();
    avisarCambioDeModo();
    avisarAutosintonia();
    vTaskDelay(pdMS_TO_TICKS(1));
}
