// Prueba del encoder del péndulo (1000 PPR, cuadratura 4× → 4000 cuentas/vuelta) con el ESP32.
//
// Sketch independiente para el IDE de Arduino (no necesita el resto del firmware ni el motor).
// Usa interrupciones en A y B, así que funciona con cualquier versión del core ESP32 (2.x o 3.x).
//
// Conexiones (ver hardware/README.md):
//   Encoder A → GPIO 32     Encoder B → GPIO 33     Encoder GND → GND del ESP32
//   Encoder Vcc → 5V (pin VIN/5V del DevKit) o lo que pida su hoja de datos
//   ¡Las señales A/B NUNCA deben llegar con más de 3.3 V al ESP32!
//
// Monitor serie: 115200 baudios. También sirve el Serial Plotter (Herramientas → Serial Plotter).
// Comandos (escribir y Enter):  z = poner a cero   p = pausar/reanudar la impresión

#include <Arduino.h>

constexpr int PIN_A = 32;
constexpr int PIN_B = 33;
constexpr int CUENTAS_POR_VUELTA = 4000;   // 1000 PPR × 4
constexpr bool INVERTIR = false;           // true si quieres el signo contrario
constexpr unsigned long PERIODO_MS = 50;   // imprime a 20 Hz

volatile int32_t g_cuentas = 0;
volatile uint32_t g_errores = 0;           // transiciones imposibles (A y B cambiaron a la vez)
volatile uint8_t g_estado = 0;             // último estado (A<<1)|B
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

// Índice = (estado anterior << 2) | estado nuevo. +1/-1 = un paso; 0 = sin cambio o inválido.
// Mismo sentido que el firmware con PCNT: A adelantada a B cuenta positivo.
const int8_t TABLA[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};

void IRAM_ATTR isrEncoder() {
    uint8_t nuevo = (digitalRead(PIN_A) << 1) | digitalRead(PIN_B);
    portENTER_CRITICAL_ISR(&g_mux);
    uint8_t idx = (g_estado << 2) | nuevo;
    if (idx == 0b0011 || idx == 0b0110 || idx == 0b1001 || idx == 0b1100) {
        g_errores++;               // se saltó un flanco: ruido o giro demasiado rápido
    } else {
        g_cuentas += TABLA[idx];
    }
    g_estado = nuevo;
    portEXIT_CRITICAL_ISR(&g_mux);
}

int32_t leerCuentas(uint32_t* errores) {
    portENTER_CRITICAL(&g_mux);
    int32_t c = g_cuentas;
    *errores = g_errores;
    portEXIT_CRITICAL(&g_mux);
    return INVERTIR ? -c : c;
}

void ponerCero() {
    portENTER_CRITICAL(&g_mux);
    g_cuentas = 0;
    g_errores = 0;
    portEXIT_CRITICAL(&g_mux);
}

void setup() {
    Serial.begin(115200);
    delay(300);

    // Pull-ups internos (~45 kΩ). Con encoder de colector abierto conviene además poner
    // resistencias externas de 2.2–4.7 kΩ de A y B a 3V3 (NO a 5 V).
    pinMode(PIN_A, INPUT_PULLUP);
    pinMode(PIN_B, INPUT_PULLUP);
    g_estado = (digitalRead(PIN_A) << 1) | digitalRead(PIN_B);
    attachInterrupt(digitalPinToInterrupt(PIN_A), isrEncoder, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_B), isrEncoder, CHANGE);

    Serial.println();
    Serial.println("Prueba de encoder: gira el eje a mano. Comandos: z = cero, p = pausa");
    Serial.printf("Niveles iniciales: A=%d B=%d (con el eje quieto deben ser 0 o 1 estables)\n",
                  digitalRead(PIN_A), digitalRead(PIN_B));
}

void loop() {
    static bool pausado = false;
    static unsigned long tPrevio = 0;
    static int32_t cPrevia = 0;

    while (Serial.available()) {
        char c = Serial.read();
        if (c == 'z' || c == 'Z') {
            ponerCero();
            cPrevia = 0;
            Serial.println("-- cero --");
        } else if (c == 'p' || c == 'P') {
            pausado = !pausado;
        }
    }

    unsigned long ahora = millis();
    if (ahora - tPrevio < PERIODO_MS) return;
    float dt = (ahora - tPrevio) / 1000.0f;
    tPrevio = ahora;

    uint32_t errores;
    int32_t c = leerCuentas(&errores);
    float grados = c * 360.0f / CUENTAS_POR_VUELTA;            // sin envolver (puede pasar de 360)
    float grados360 = fmodf(grados, 360.0f);                    // envuelto a [0, 360)
    if (grados360 < 0) grados360 += 360.0f;
    float rpm = (c - cPrevia) * 60.0f / (CUENTAS_POR_VUELTA * dt);
    cPrevia = c;

    if (pausado) return;
    // Formato "nombre:valor" → lo entienden el Monitor Serie y el Serial Plotter
    Serial.printf("cuentas:%ld angulo:%.2f angulo360:%.2f rpm:%.1f errores:%lu\n",
                  (long)c, grados, grados360, rpm, (unsigned long)errores);
}
