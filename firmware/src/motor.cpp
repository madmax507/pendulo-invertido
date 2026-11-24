#include "motor.h"

#include <Arduino.h>
#include "esp_arduino_version.h"
#include "soc/gpio_reg.h"

#include "config.h"

static_assert(PIN_STEP < 32 && PIN_DIR < 32, "STEP y DIR deben ser GPIO < 32 (se escriben por registro)");

// Generación de pulsos por "acumulador de fase" (DDS) dentro de una ISR de temporizador de hardware
// a ISR_HZ. En cada tick se suma g_incremento; cuando el acumulador desborda (carry) se da un paso.
// La frecuencia de pasos es f = ISR_HZ · g_incremento / 2³². El pulso STEP dura un tick (50 µs, el
// A4988 pide ≥ 1 µs). No se usa delay() ni se bloquea el lazo de control.
namespace {

hw_timer_t* g_temporizador = nullptr;

volatile uint32_t g_incremento = 0;     // lo escribe el lazo de control, lo lee la ISR
volatile bool g_adelante = true;        // sentido comandado
volatile bool g_habilitado = false;
volatile int32_t g_pasos = 0;           // cuenta con signo de los pasos dados

uint32_t g_acumulador = 0;              // solo la ISR
bool g_dirAplicada = true;              // nivel de DIR ya escrito en el pin
bool g_pulsoAlto = false;               // STEP está en alto (hay que bajarlo en el siguiente tick)
bool g_pulsoPendiente = false;          // se cambió DIR; el paso se da en el siguiente tick

void IRAM_ATTR escribirDir(bool adelante) {
    const bool nivel = (adelante != DIR_INVERTIDA);
    REG_WRITE(nivel ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1u << PIN_DIR);
}

void IRAM_ATTR isrPasos() {
    if (g_pulsoAlto) {                                   // terminar el pulso anterior
        REG_WRITE(GPIO_OUT_W1TC_REG, 1u << PIN_STEP);
        g_pulsoAlto = false;
        return;
    }
    if (!g_habilitado || g_incremento == 0) {
        g_pulsoPendiente = false;
        return;
    }
    bool dar_paso = g_pulsoPendiente;
    if (!dar_paso) {
        const uint32_t previo = g_acumulador;
        g_acumulador += g_incremento;
        dar_paso = g_acumulador < previo;                // carry: toca un paso
    }
    if (!dar_paso) return;

    const bool adelante = g_adelante;
    if (adelante != g_dirAplicada) {                     // DIR debe cambiar antes del flanco de STEP
        escribirDir(adelante);
        g_dirAplicada = adelante;
        g_pulsoPendiente = true;                         // el paso sale en el siguiente tick
        return;
    }
    g_pulsoPendiente = false;
    REG_WRITE(GPIO_OUT_W1TS_REG, 1u << PIN_STEP);
    g_pulsoAlto = true;
    g_pasos = g_pasos + (adelante ? 1 : -1);
}

}  // namespace

namespace motor {

void iniciar() {
    // El motor arranca deshabilitado: ENABLE en alto ANTES de configurar el pin como salida
    digitalWrite(PIN_EN, HIGH);
    pinMode(PIN_EN, OUTPUT);
    digitalWrite(PIN_STEP, LOW);
    pinMode(PIN_STEP, OUTPUT);
    digitalWrite(PIN_DIR, DIR_INVERTIDA ? HIGH : LOW);
    pinMode(PIN_DIR, OUTPUT);
    g_dirAplicada = true;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    // Arduino-ESP32 3.x: se pide la frecuencia del contador directamente
    g_temporizador = timerBegin(1000000);                // 1 MHz (1 tick = 1 µs)
    timerAttachInterrupt(g_temporizador, &isrPasos);
    timerAlarm(g_temporizador, 1000000 / ISR_HZ, true, 0);
#else
    // Arduino-ESP32 2.x
    g_temporizador = timerBegin(0, 80, true);            // 80 MHz / 80 = 1 MHz (1 tick = 1 µs)
    timerAttachInterrupt(g_temporizador, &isrPasos, true);
    timerAlarmWrite(g_temporizador, 1000000 / ISR_HZ, true);
    timerAlarmEnable(g_temporizador);
#endif
}

void habilitar(bool activo) {
    if (!activo) g_incremento = 0;
    g_habilitado = activo;
    digitalWrite(PIN_EN, activo ? LOW : HIGH);
}

void velocidad(float w) {
    float f = fabsf(w) * PASOS_POR_VUELTA / (2.0f * PI_F);   // pasos/s
    if (f > F_PASOS_MAX) f = F_PASOS_MAX;
    if (w != 0.0f) g_adelante = (w > 0.0f);
    g_incremento = static_cast<uint32_t>(static_cast<double>(f) / ISR_HZ * 4294967296.0);
}

int32_t pasos() { return g_pasos; }

void cero() { g_pasos = 0; }

}  // namespace motor
