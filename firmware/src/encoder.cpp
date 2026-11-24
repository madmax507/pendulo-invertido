#include "encoder.h"

#include <Arduino.h>
#include "esp_arduino_version.h"

#include "config.h"

// Encoder en cuadratura 4× con el periférico PCNT. Dos canales: el canal A cuenta los flancos de A
// (B decide el sentido) y el canal B los de B (A decide el sentido) → 4000 cuentas/vuelta con 1000 PPR.
// Arduino-ESP32 3.x (ESP-IDF 5) usa el driver nuevo "pulse_cnt"; la 2.x (ESP-IDF 4) el clásico "pcnt".
// Ambos quedan configurados igual: con A adelantada a B la cuenta sube.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#else
#include "driver/pcnt.h"
#endif

namespace {

constexpr int LIMITE = 32000;       // al llegar a ±LIMITE el contador de hardware se reinicia a 0

int g_previo = 0;                   // última lectura cruda
int32_t g_total = 0;                // cuentas acumuladas sin desbordes

#if ESP_ARDUINO_VERSION_MAJOR >= 3
pcnt_unit_handle_t g_unidad = nullptr;

int leerCrudo() {
    int v = 0;
    pcnt_unit_get_count(g_unidad, &v);
    return v;
}
void limpiar() { pcnt_unit_clear_count(g_unidad); }
#else
constexpr pcnt_unit_t UNIDAD = PCNT_UNIT_0;

int leerCrudo() {
    int16_t v = 0;
    pcnt_get_counter_value(UNIDAD, &v);
    return v;
}
void limpiar() { pcnt_counter_clear(UNIDAD); }
#endif

}  // namespace

namespace encoder {

void iniciar() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    pcnt_unit_config_t ucfg = {};
    ucfg.low_limit = -LIMITE;
    ucfg.high_limit = LIMITE;
    pcnt_new_unit(&ucfg, &g_unidad);

    pcnt_glitch_filter_config_t filtro = {};
    filtro.max_glitch_ns = 1000;                // ignora pulsos de menos de 1 µs
    pcnt_unit_set_glitch_filter(g_unidad, &filtro);

    pcnt_chan_config_t ca = {};
    ca.edge_gpio_num = PIN_ENC_A;
    ca.level_gpio_num = PIN_ENC_B;
    pcnt_channel_handle_t canalA = nullptr;
    pcnt_new_channel(g_unidad, &ca, &canalA);

    pcnt_chan_config_t cb = {};
    cb.edge_gpio_num = PIN_ENC_B;
    cb.level_gpio_num = PIN_ENC_A;
    pcnt_channel_handle_t canalB = nullptr;
    pcnt_new_channel(g_unidad, &cb, &canalB);

    // Flanco de subida / bajada; nivel del otro canal alto = mantener, bajo = invertir
    pcnt_channel_set_edge_action(canalA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(canalA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(canalB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(canalB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    gpio_pullup_en(static_cast<gpio_num_t>(PIN_ENC_A));   // además de las resistencias externas
    gpio_pullup_en(static_cast<gpio_num_t>(PIN_ENC_B));

    pcnt_unit_enable(g_unidad);
    pcnt_unit_clear_count(g_unidad);
    pcnt_unit_start(g_unidad);
#else
    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);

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

    // Mismos modos de nivel que el canal 0 (invertir con el control en bajo). Con KEEP/REVERSE
    // cruzados los dos canales se anulan y el conteo neto queda en 0 al girar.
    cfg.pulse_gpio_num = static_cast<gpio_num_t>(PIN_ENC_B);
    cfg.ctrl_gpio_num = static_cast<gpio_num_t>(PIN_ENC_A);
    cfg.channel = PCNT_CHANNEL_1;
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
#endif
    cero();
}

void cero() {
    limpiar();
    g_previo = 0;
    g_total = 0;
}

int32_t cuentas() {
    const int crudo = leerCrudo();
    int32_t delta = crudo - g_previo;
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
