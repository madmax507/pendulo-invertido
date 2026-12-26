// Encoder en cuadratura (x4) con el periférico PCNT. Tomado de pendulo_invertido.
#pragma once

#include <stdint.h>

namespace encoder {

void iniciar();          // configura PCNT y pone la cuenta en 0
int32_t cuentas();       // cuentas acumuladas; llamar al menos cada ~100 ms (aquí cada 5 ms)

}  // namespace encoder
