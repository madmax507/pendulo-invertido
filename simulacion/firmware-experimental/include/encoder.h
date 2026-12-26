// Lectura del encoder en cuadratura (4×) con el periférico PCNT del ESP32.
#pragma once

#include <stdint.h>

namespace encoder {

void iniciar();          // configura PCNT (unidad 0, dos canales → 4× cuadratura)
int32_t cuentas();       // cuentas acumuladas desde el último cero; llamar al menos cada ~100 ms
void cero();             // pone el conteo en 0 (la referencia: péndulo colgando = α = π)

}  // namespace encoder
