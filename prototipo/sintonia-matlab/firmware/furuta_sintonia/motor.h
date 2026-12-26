// A4988: pulsos STEP generados por un temporizador de hardware. Tomado de pendulo_invertido.
#pragma once

#include <stdint.h>

namespace motor {

void iniciar(bool invertido);   // pines y temporizador; el motor queda DESHABILITADO
void habilitar(bool activo);    // ENABLE del A4988 (activo en bajo)
void invertir(bool invertido);  // cambia el sentido de DIR (solo con el motor deshabilitado)
void velocidad(float gradosPorSegundo);   // llamar en cada periodo de control
int32_t pasos();                // pasos dados con signo desde el arranque

}  // namespace motor
