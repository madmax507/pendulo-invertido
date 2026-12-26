// Motor paso a paso con driver A4988: pulsos STEP generados por un temporizador de hardware.
#pragma once

#include <stdint.h>

namespace motor {

void iniciar();               // pines y temporizador; el motor queda DESHABILITADO
void habilitar(bool activo);  // ENABLE del A4988 (activo en bajo); al deshabilitar se detienen los pasos
void velocidad(float w);      // velocidad angular comandada [rad/s], con signo (+ = sentido +θ)
int32_t pasos();              // pasos dados desde el último cero (θ = pasos·2π/3200)
void cero();                  // pone el conteo de pasos en 0 (solo con el motor deshabilitado)

}  // namespace motor
