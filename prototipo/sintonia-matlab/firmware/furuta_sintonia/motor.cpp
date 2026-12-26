#include "motor.h"

#include <Arduino.h>
#include "soc/gpio_reg.h"

#include "config.h"

static_assert(PIN_STEP < 32 && PIN_DIR < 32, "STEP y DIR deben ser GPIO < 32");

// Acumulador de fase (DDS) en una ISR de temporizador a ISR_HZ: cuando el acumulador
// desborda se da un paso. El pulso STEP dura un tick (50 µs; el A4988 pide >= 1 µs).
namespace {

hw_timer_t* g_temporizador = nullptr;

volatile uint32_t g_incremento = 0;
volatile bool g_adelante = true;
volatile bool g_habilitado = false;
volatile bool g_invertido = false;
volatile int32_t g_pasos = 0;
volatile uint32_t g_vigilancia = 0;     // ticks desde la última orden de velocidad

uint32_t g_acumulador = 0;
bool g_dirAplicada = true;
bool g_pulsoAlto = false;
bool g_pulsoPendiente = false;

void IRAM_ATTR escribirDir(bool adelante) {
    const bool nivel = (adelante != g_invertido);
    REG_WRITE(nivel ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1u << PIN_DIR);
}

void IRAM_ATTR isrPasos() {
    if (g_vigilancia < ISR_VIGILANCIA_TICKS) {
        g_vigilancia = g_vigilancia + 1;
    } else {
        g_incremento = 0;               // el lazo de control dejó de responder
    }
    if (g_pulsoAlto) {                  // terminar el pulso anterior
        REG_WRITE(GPIO_OUT_W1TC_REG, 1u << PIN_STEP);
        g_pulsoAlto = false;
        return;
    }
    if (!g_habilitado || g_incremento == 0) {
        g_pulsoPendiente = false;
        return;
    }
    bool darPaso = g_pulsoPendiente;
    if (!darPaso) {
        const uint32_t previo = g_acumulador;
        g_acumulador += g_incremento;
        darPaso = g_acumulador < previo;
    }
    if (!darPaso) return;

    const bool adelante = g_adelante;
    if (adelante != g_dirAplicada) {    // DIR debe cambiar antes del flanco de STEP
        escribirDir(adelante);
        g_dirAplicada = adelante;
        g_pulsoPendiente = true;
        return;
    }
    g_pulsoPendiente = false;
    REG_WRITE(GPIO_OUT_W1TS_REG, 1u << PIN_STEP);
    g_pulsoAlto = true;
    g_pasos = g_pasos + (adelante ? 1 : -1);
}

}  // namespace

namespace motor {

void iniciar(bool invertido) {
    digitalWrite(PIN_EN, HIGH);         // deshabilitado ANTES de configurar el pin como salida
    pinMode(PIN_EN, OUTPUT);
    digitalWrite(PIN_STEP, LOW);
    pinMode(PIN_STEP, OUTPUT);
    pinMode(PIN_DIR, OUTPUT);
    invertir(invertido);

    g_temporizador = timerBegin(1000000);                // 1 MHz
    timerAttachInterrupt(g_temporizador, &isrPasos);
    timerAlarm(g_temporizador, 1000000 / ISR_HZ, true, 0);
}

void habilitar(bool activo) {
    if (!activo) g_incremento = 0;
    g_habilitado = activo;
    digitalWrite(PIN_EN, activo ? LOW : HIGH);
}

void invertir(bool invertido) {
    g_invertido = invertido;
    escribirDir(g_dirAplicada);
}

void velocidad(float gradosPorSegundo) {
    const float f = fabsf(gradosPorSegundo) * PASOS_POR_VUELTA / 360.0f;   // pasos/s
    if (gradosPorSegundo != 0.0f) g_adelante = (gradosPorSegundo > 0.0f);
    g_incremento = static_cast<uint32_t>(static_cast<double>(f) / ISR_HZ * 4294967296.0);
    g_vigilancia = 0;
}

int32_t pasos() { return g_pasos; }

}  // namespace motor
