#include "encoder.h"

#include <Arduino.h>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_arduino_version.h"

#include "config.h"

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "Usa la placa 'esp32 by Espressif' version 3.x"
#endif

// Canal A: cuenta los flancos de A (B decide el sentido). Canal B: los de B (A decide).
// Sentido idéntico al de la tabla de interrupciones de furuta_pid.ino
// (flanco de subida de A con B en bajo = +1).
namespace {

constexpr int LIMITE = 32000;   // al llegar a ±LIMITE el contador de hardware vuelve a 0

pcnt_unit_handle_t g_unidad = nullptr;
int g_previo = 0;
int32_t g_total = 0;

}  // namespace

namespace encoder {

void iniciar() {
    pcnt_unit_config_t ucfg = {};
    ucfg.low_limit = -LIMITE;
    ucfg.high_limit = LIMITE;
    ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &g_unidad));

    pcnt_glitch_filter_config_t filtro = {};
    filtro.max_glitch_ns = 1000;                // ignora pulsos de menos de 1 µs
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(g_unidad, &filtro));

    pcnt_chan_config_t ca = {};
    ca.edge_gpio_num = PIN_ENC_A;
    ca.level_gpio_num = PIN_ENC_B;
    pcnt_channel_handle_t canalA = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(g_unidad, &ca, &canalA));

    pcnt_chan_config_t cb = {};
    cb.edge_gpio_num = PIN_ENC_B;
    cb.level_gpio_num = PIN_ENC_A;
    pcnt_channel_handle_t canalB = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(g_unidad, &cb, &canalB));

    // Flanco de subida / bajada; nivel del otro canal alto = mantener, bajo = invertir
    pcnt_channel_set_edge_action(canalA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(canalA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(canalB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(canalB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    gpio_pullup_en(static_cast<gpio_num_t>(PIN_ENC_A));   // además de las resistencias externas
    gpio_pullup_en(static_cast<gpio_num_t>(PIN_ENC_B));

    ESP_ERROR_CHECK(pcnt_unit_enable(g_unidad));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(g_unidad));
    ESP_ERROR_CHECK(pcnt_unit_start(g_unidad));
}

int32_t cuentas() {
    int crudo = 0;
    pcnt_unit_get_count(g_unidad, &crudo);
    int32_t delta = crudo - g_previo;
    // En 5 ms el cambio real es pequeño: un salto enorme indica que el contador volvió a 0
    if (delta < -LIMITE / 2) {
        delta += LIMITE;
    } else if (delta > LIMITE / 2) {
        delta -= LIMITE;
    }
    g_previo = crudo;
    g_total += delta;
    return g_total;
}

}  // namespace encoder
