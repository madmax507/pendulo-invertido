#include "encoder.h"

#include <Arduino.h>
#include "driver/pcnt.h"

#include "config.h"

namespace {

constexpr pcnt_unit_t UNIDAD = PCNT_UNIT_0;
constexpr int16_t LIMITE = 32000;   // al llegar a ±LIMITE el contador de hardware se reinicia a 0

int16_t g_previo = 0;               // última lectura cruda
int32_t g_total = 0;                // cuentas acumuladas sin desbordes

}  // namespace

namespace encoder {

void iniciar() {
    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);

    // Canal 0: A es la señal y B decide el sentido. Canal 1: al revés. Entre los dos se cuentan
    // los 4 flancos de cada periodo (cuadratura 4×) → 4000 cuentas/vuelta con 1000 PPR.
    pcnt_config_t cfg = {};
    cfg.pulse_gpio_num = static_cast<gpio_num_t>(PIN_ENC_A);
    cfg.ctrl_gpio_num = static_cast<gpio_num_t>(PIN_ENC_B);
    cfg.unit = UNIDAD;
    cfg.channel = PCNT_CHANNEL_0;
    cfg.pos_mode = PCNT_COUNT_DEC;
    cfg.neg_mode = PCNT_COUNT_INC;
    cfg.lctrl_mode = PCNT_MODE_REVERSE;
    cfg.hctrl_mode = PCNT_MODE_KEEP;
    cfg.counter_h_lim = LIMITE;
    cfg.counter_l_lim = -LIMITE;
    pcnt_unit_config(&cfg);

    cfg.pulse_gpio_num = static_cast<gpio_num_t>(PIN_ENC_B);
    cfg.ctrl_gpio_num = static_cast<gpio_num_t>(PIN_ENC_A);
    cfg.channel = PCNT_CHANNEL_1;
    // Mismos modos de nivel que el canal 0 (invertir con el control en bajo). Con KEEP/REVERSE
    // cruzados los dos canales se anulan y el conteo neto queda en 0 al girar.
    cfg.pos_mode = PCNT_COUNT_INC;
    cfg.neg_mode = PCNT_COUNT_DEC;
    cfg.lctrl_mode = PCNT_MODE_REVERSE;
    cfg.hctrl_mode = PCNT_MODE_KEEP;
    pcnt_unit_config(&cfg);

    // Filtro de glitches: ignora pulsos de menos de 100 ciclos de APB (80 MHz → 1.25 µs)
    pcnt_set_filter_value(UNIDAD, 100);
    pcnt_filter_enable(UNIDAD);

    pcnt_counter_pause(UNIDAD);
    pcnt_counter_clear(UNIDAD);
    pcnt_counter_resume(UNIDAD);
    cero();
}

void cero() {
    pcnt_counter_clear(UNIDAD);
    g_previo = 0;
    g_total = 0;
}

int32_t cuentas() {
    int16_t crudo = 0;
    pcnt_get_counter_value(UNIDAD, &crudo);
    int32_t delta = static_cast<int32_t>(crudo) - g_previo;
    // Entre dos lecturas (5 ms) el cambio real es de unas pocas decenas de cuentas. Un salto enorme
    // significa que el contador llegó a ±LIMITE y volvió a 0: se recupera el tramo que falta.
    if (delta < -LIMITE / 2) {
        delta += LIMITE;
    } else if (delta > LIMITE / 2) {
        delta -= LIMITE;
    }
    g_previo = crudo;
    g_total += delta;
    return ENCODER_INVERTIDO ? -g_total : g_total;
}

}  // namespace encoder
