// Péndulo de Furuta: sintonización MANUAL del PID en tiempo real desde MATLAB.
// ESP32 + A4988 + NEMA 17 + encoder incremental 1000 P/R.  Placa: esp32 by Espressif 3.x.
// No necesita librerías externas.
//
//   - Tarea "control": lazo fijo de 5 ms (nucleo.cpp). Es la única que toca el controlador.
//   - ISR de temporizador (motor.cpp): pulsos STEP.   PCNT (encoder.cpp): cuadratura.
//   - loop(): puerto serie. Se comunica con la tarea por dos colas, sin bloquearla.
//
// PROTOCOLO (líneas de texto, 921600 baudios, terminadas en '\n')
//   PC -> ESP32
//     H                       latido (si no llega nada en 500 ms, el motor se apaga)
//     G kp ki kd kbp kbv      ganancias (se aplican todas a la vez, sin parar el lazo)
//     R                       iniciar (arranca cuando el péndulo está cerca de la vertical)
//     L                       swing-up: levanta desde abajo y pasa al PID (pide Kp > 0)
//     F fuerza                empuje del swing-up [°/s²], de 0 a 5000 (no se guarda)
//     A valor                 energía del swing-up: g / longitud equivalente [1/s²] (solo en reposo; se guarda)
//     P                       medir el periodo colgando y fijar A = (2π/T)² (solo en reposo; se guarda)
//     V 0|1                   recuperación: si se cae equilibrando, volver al swing-up (no se guarda)
//     X                       PARO
//     U / Z                   "vertical aquí" / "colgando aquí" (solo en reposo)
//     T                       prueba de motor: +30°, pausa, regresa (solo en reposo)
//     SE 0|1 / SM 0|1         invertir encoder / motor (solo en reposo; se guarda)
//     ?                       pedir estado
//   ESP32 -> PC
//     FURUTA,1                al arrancar
//     D,t_ms,estado,alfa,brazo,u,velocidad      (°, °, °/s², °/s)
//     S,estado,falla,kp,ki,kd,kbp,kbv,invEnc,invMot,sobretiempos,fuerza,energiaA,recuperar,recuperaciones
//     E,texto                 orden rechazada
//   estado: 0 reposo, 1 armado, 2 equilibrando, 3 prueba de motor, 4 swing-up, 5 midiendo periodo
//   falla : 0 ninguna, 1 caída (>20°), 2 límite del brazo, 3 sin comunicación,
//           4 el swing-up no logró capturar a tiempo, 5 no se pudo medir el periodo

#include <Arduino.h>
#include <Preferences.h>

#include "config.h"
#include "encoder.h"
#include "motor.h"
#include "nucleo.h"

namespace {

struct Orden {
    char tipo;               // G R L F A P V X U Z T E(inv. encoder) M(inv. motor) ?
    bool valor;
    float fuerza;
    float energia;
    nucleo::Ganancias g;
};

struct Mensaje {
    char tipo;               // 'D' datos, 'S' estado, 'E' error
    uint32_t t_ms;
    uint8_t estado, falla;
    float alfa, brazo, u, velocidad;
    nucleo::Ganancias g;
    bool invEnc, invMot;
    uint32_t sobretiempos;
    float fuerza;
    float energia;
    bool recuperar;
    uint32_t recuperaciones;
    const char* texto;
};

QueueHandle_t g_ordenes = nullptr;   // loop() -> control
QueueHandle_t g_salida = nullptr;    // control -> loop()
volatile uint32_t g_ultimoRx = 0;    // millis() del último mensaje válido de la PC
volatile bool g_paroUrgente = false; // respaldo si la cola de órdenes estuviera llena

nucleo::Nucleo g_nucleo;             // solo lo usa la tarea de control (tras setup)
bool g_invEncGuardado = ENCODER_INVERTIDO_INICIAL;
bool g_invMotGuardado = MOTOR_INVERTIDO_INICIAL;
float g_energiaGuardada = ENERGIA_A;

// ----------------------------------- Tarea de control -----------------------------------
void enviarEstado(uint32_t sobretiempos) {
    Mensaje m = {};
    m.tipo = 'S';
    m.estado = g_nucleo.estado();
    m.falla = g_nucleo.falla();
    m.g = g_nucleo.ganancias();
    m.invEnc = g_nucleo.encoderInvertido();
    m.invMot = g_nucleo.motorInvertido();
    m.sobretiempos = sobretiempos;
    m.fuerza = g_nucleo.fuerza();
    m.energia = g_nucleo.energia();
    m.recuperar = g_nucleo.recuperar();
    m.recuperaciones = g_nucleo.recuperaciones();
    xQueueSend(g_salida, &m, 0);
}

void enviarError(const char* texto) {
    Mensaje m = {};
    m.tipo = 'E';
    m.texto = texto;
    xQueueSend(g_salida, &m, 0);
}

void atender(const Orden& o) {
    switch (o.tipo) {
        case 'G':
            if (!g_nucleo.ponerGanancias(o.g)) enviarError("ganancias no validas (Kp, Ki, Kd >= 0)");
            break;
        case 'R':
            if (!g_nucleo.armar()) enviarError("ya esta en marcha");
            break;
        case 'L':
            if (!g_nucleo.levantar()) enviarError("swing-up: solo en reposo y con Kp > 0");
            break;
        case 'F':
            if (!g_nucleo.ponerFuerza(o.fuerza)) enviarError("fuerza no valida (0 a 5000)");
            break;
        case 'A':
            if (!g_nucleo.ponerEnergia(o.energia)) enviarError("energia: solo en reposo y de 20 a 400");
            break;
        case 'P':
            if (!g_nucleo.medirPeriodo()) enviarError("medir periodo: solo en reposo");
            break;
        case 'V':
            g_nucleo.ponerRecuperar(o.valor);
            break;
        case 'X':
            g_nucleo.paro();
            break;
        case 'U':
            if (!g_nucleo.verticalAqui()) enviarError("solo en reposo");
            break;
        case 'Z':
            if (!g_nucleo.colgandoAqui()) enviarError("solo en reposo");
            break;
        case 'T':
            if (!g_nucleo.probarMotor()) enviarError("solo en reposo");
            break;
        case 'E':
            if (!g_nucleo.invertirEncoder(o.valor)) enviarError("solo en reposo");
            break;
        case 'M':
            if (g_nucleo.invertirMotor(o.valor)) motor::invertir(o.valor);
            else enviarError("solo en reposo");
            break;
        default:
            break;
    }
}

void tareaControl(void*) {
    TickType_t despertar = xTaskGetTickCount();
    uint32_t tick = 0;
    uint32_t sobretiempos = 0;
    nucleo::Estado previo = nucleo::ESPERA;
    bool habilitado = false;

    for (;;) {
        // Periodo fijo; pdFALSE significa que el ciclo anterior se pasó de su tiempo
        if (xTaskDelayUntil(&despertar, pdMS_TO_TICKS(PERIODO_MS)) == pdFALSE) ++sobretiempos;
        ++tick;

        bool informar = false;
        Orden o;
        while (xQueueReceive(g_ordenes, &o, 0) == pdTRUE) {
            atender(o);
            informar = true;
        }
        if (g_paroUrgente) {
            g_paroUrgente = false;
            g_nucleo.paro();
            informar = true;
        }

        const uint32_t ultimo = g_ultimoRx;       // leer antes que millis()
        const uint32_t ahora = millis();
        const nucleo::Salida s = g_nucleo.paso(encoder::cuentas(), motor::pasos(), ahora - ultimo);

        // Actuación
        motor::velocidad(s.velocidad);
        if (s.habilitar != habilitado) {
            habilitado = s.habilitar;
            motor::habilitar(habilitado);
        }

        // Telemetría (si la cola está llena se descarta: el control nunca espera)
        const nucleo::Estado estado = g_nucleo.estado();
        if (informar || estado != previo) enviarEstado(sobretiempos);
        // En marcha se envían todas las muestras, incluida la primera tras detenerse
        if (estado != nucleo::ESPERA || previo != nucleo::ESPERA || tick % DIVISOR_TELEMETRIA_REPOSO == 0) {
            Mensaje m = {};
            m.tipo = 'D';
            m.t_ms = ahora;
            m.estado = estado;
            m.alfa = s.alfa;
            m.brazo = s.brazo;
            m.u = s.u;
            m.velocidad = s.velocidad;
            xQueueSend(g_salida, &m, 0);
        }
        previo = estado;
    }
}

// ----------------------------------- Puerto serie -----------------------------------
void ordenar(const Orden& o) {
    if (xQueueSend(g_ordenes, &o, 0) != pdTRUE && o.tipo == 'X') g_paroUrgente = true;
}

// Lee exactamente n números separados por espacios; rechaza líneas incompletas o con basura
bool leerNumeros(const char* p, float* destino, int n) {
    for (int i = 0; i < n; ++i) {
        char* fin = nullptr;
        destino[i] = strtof(p, &fin);
        if (fin == p) return false;
        p = fin;
    }
    while (*p == ' ') ++p;
    return *p == '\0';
}

void procesarLinea(const char* linea) {
    Orden o = {};
    if (strlen(linea) == 1 && strchr("HRLPXUZT?", linea[0])) {
        g_ultimoRx = millis();
        if (linea[0] == 'H') return;
        o.tipo = linea[0];
        ordenar(o);
        return;
    }
    if (strncmp(linea, "G ", 2) == 0) {
        float v[5];
        if (leerNumeros(linea + 2, v, 5)) {
            g_ultimoRx = millis();
            o.tipo = 'G';
            o.g.kp = v[0];
            o.g.ki = v[1];
            o.g.kd = v[2];
            o.g.kbp = v[3];
            o.g.kbv = v[4];
            ordenar(o);
            return;
        }
    }
    if (strncmp(linea, "F ", 2) == 0) {
        float v;
        if (leerNumeros(linea + 2, &v, 1)) {
            g_ultimoRx = millis();
            o.tipo = 'F';
            o.fuerza = v;
            ordenar(o);
            return;
        }
    }
    if (strncmp(linea, "A ", 2) == 0) {
        float v;
        if (leerNumeros(linea + 2, &v, 1)) {
            g_ultimoRx = millis();
            o.tipo = 'A';
            o.energia = v;
            ordenar(o);
            return;
        }
    }
    if (strncmp(linea, "V ", 2) == 0 && (strcmp(linea + 2, "0") == 0 || strcmp(linea + 2, "1") == 0)) {
        g_ultimoRx = millis();
        o.tipo = 'V';
        o.valor = (linea[2] == '1');
        ordenar(o);
        return;
    }
    if ((strncmp(linea, "SE ", 3) == 0 || strncmp(linea, "SM ", 3) == 0) &&
        (strcmp(linea + 3, "0") == 0 || strcmp(linea + 3, "1") == 0)) {
        g_ultimoRx = millis();
        o.tipo = (linea[1] == 'E') ? 'E' : 'M';
        o.valor = (linea[3] == '1');
        ordenar(o);
        return;
    }
    Serial.println("E,orden no reconocida");
}

void leerSerial() {
    static char buffer[96];
    static size_t n = 0;
    static bool desbordada = false;
    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            buffer[n] = '\0';
            if (n > 0 && !desbordada) procesarLinea(buffer);
            n = 0;
            desbordada = false;
        } else if (n < sizeof(buffer) - 1) {
            buffer[n++] = c;
        } else {
            desbordada = true;      // línea demasiado larga: se descarta completa
        }
    }
}

void guardarSignos(bool invEnc, bool invMot) {
    Preferences prefs;
    if (!prefs.begin("sintonia", false)) return;
    prefs.putBool("invEnc", invEnc);
    prefs.putBool("invMot", invMot);
    prefs.end();
    g_invEncGuardado = invEnc;
    g_invMotGuardado = invMot;
}

void guardarEnergia(float energia) {
    Preferences prefs;
    if (!prefs.begin("sintonia", false)) return;
    prefs.putFloat("energiaA", energia);
    prefs.end();
    g_energiaGuardada = energia;
}

void escribirSalida() {
    Mensaje m;
    // Como máximo unas pocas líneas por vuelta, para no dejar de leer órdenes
    for (int i = 0; i < 16 && xQueueReceive(g_salida, &m, 0) == pdTRUE; ++i) {
        if (m.tipo == 'D') {
            Serial.printf("D,%lu,%u,%.2f,%.2f,%.1f,%.2f\n", static_cast<unsigned long>(m.t_ms), m.estado,
                          m.alfa, m.brazo, m.u, m.velocidad);
        } else if (m.tipo == 'S') {
            // La flash solo se escribe con el motor parado
            if (m.estado == nucleo::ESPERA && (m.invEnc != g_invEncGuardado || m.invMot != g_invMotGuardado)) {
                guardarSignos(m.invEnc, m.invMot);
            }
            if (m.estado == nucleo::ESPERA && m.energia != g_energiaGuardada) guardarEnergia(m.energia);
            Serial.printf("S,%u,%u,%.6g,%.6g,%.6g,%.6g,%.6g,%d,%d,%lu,%.6g,%.6g,%d,%lu\n", m.estado, m.falla, m.g.kp, m.g.ki,
                          m.g.kd, m.g.kbp, m.g.kbv, m.invEnc, m.invMot,
                          static_cast<unsigned long>(m.sobretiempos), m.fuerza, m.energia,
                          m.recuperar, static_cast<unsigned long>(m.recuperaciones));
        } else {
            Serial.printf("E,%s\n", m.texto);
        }
    }
}

}  // namespace

void setup() {
    // Lo primero: motor deshabilitado
    digitalWrite(PIN_EN, HIGH);
    pinMode(PIN_EN, OUTPUT);

    Preferences prefs;
    if (prefs.begin("sintonia", true)) {
        g_invEncGuardado = prefs.getBool("invEnc", ENCODER_INVERTIDO_INICIAL);
        g_invMotGuardado = prefs.getBool("invMot", MOTOR_INVERTIDO_INICIAL);
        g_energiaGuardada = prefs.getFloat("energiaA", ENERGIA_A);
        prefs.end();
    }

    Serial.setRxBufferSize(1024);
    Serial.setTxBufferSize(2048);
    Serial.begin(BAUDIOS);

    encoder::iniciar();
    motor::iniciar(g_invMotGuardado);
    // Se asume el péndulo COLGANDO quieto al encender
    g_nucleo.iniciar(encoder::cuentas(), motor::pasos(), g_invEncGuardado, g_invMotGuardado);
    if (!g_nucleo.ponerEnergia(g_energiaGuardada)) g_energiaGuardada = ENERGIA_A;   // valor guardado corrupto

    g_ordenes = xQueueCreate(16, sizeof(Orden));
    g_salida = xQueueCreate(100, sizeof(Mensaje));

    Serial.println();
    Serial.println("FURUTA,1");
    xTaskCreatePinnedToCore(tareaControl, "control", 4096, nullptr, 5, nullptr, 1);
}

void loop() {
    leerSerial();
    escribirSalida();
    vTaskDelay(1);     // cede el procesador; el periodo del control no depende de loop()
}
