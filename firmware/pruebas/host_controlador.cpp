// Arnés para correr en el PC la lógica de control del firmware (controlador.cpp) y compararla con Python.
// Lo usa simulacion/verificar_firmware.py. Protocolo por stdin/stdout (una orden por línea):
//   S theta thetad alfa alfad   → imprime: u_swingup u_lqr V capturado
//   R                           → reinicia el PID
//   P alfa                      → imprime: u_pid (PID con su estado interno)
//   L u thetad                  → imprime: u limitada
//   E angulo                    → imprime: angulo envuelto a (-π, π]
#include <cstdio>

#include "controlador.h"

int main() {
    ctrl::PID pid;
    char orden = 0;
    while (std::scanf(" %c", &orden) == 1) {
        if (orden == 'S') {
            ctrl::Estado x{};
            if (std::scanf("%f %f %f %f", &x.theta, &x.thetad, &x.alfa, &x.alfad) != 4) return 1;
            std::printf("%.9g %.9g %.9g %d\n", ctrl::swingup(x), ctrl::lqr(x), ctrl::funcionV(x),
                        ctrl::capturado(x) ? 1 : 0);
        } else if (orden == 'R') {
            pid.reiniciar();
        } else if (orden == 'P') {
            ctrl::Estado x{};
            if (std::scanf("%f", &x.alfa) != 1) return 1;
            std::printf("%.9g\n", pid.calcular(x));
        } else if (orden == 'L') {
            float u = 0.0f, thetad = 0.0f;
            if (std::scanf("%f %f", &u, &thetad) != 2) return 1;
            std::printf("%.9g\n", ctrl::limitarU(u, thetad));
        } else if (orden == 'E') {
            float a = 0.0f;
            if (std::scanf("%f", &a) != 1) return 1;
            std::printf("%.9g\n", ctrl::envolver(a));
        } else {
            return 1;
        }
    }
    return 0;
}
