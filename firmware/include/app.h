// Interfaz entre el lazo de control (main.cpp) y las interfaces de usuario (Serial y web.cpp).
// Todas las funciones se pueden llamar desde otra tarea: no bloquean el lazo de 200 Hz.
#pragma once

#include <stdint.h>

namespace app {

struct Muestra {
    uint32_t t_ms;
    uint8_t modo;               // 0 = ESPERA, 1 = SWINGUP, 2 = BALANCEO, 3 = FALLO
    uint8_t evento;             // 1 = en esta muestra empezó un empujón de prueba
    float alfa, alfad, theta, thetad, u, f_pasos;
};

struct Resumen {
    uint8_t modo;
    const char* nombreModo;
    const char* falla;
    bool lqr;
    float kp, ki, kd;
    uint32_t sobretiempos;
    // Auto-sintonía
    uint8_t autoFase;           // 0 = inactivo, 1 = probando, 2 = terminado, 3 = abortado
    int autoRonda, autoPruebas;
    float autoJ0, autoJ;        // costo con las ganancias de partida y el mejor encontrado
    const char* autoMensaje;
};

Resumen resumen();

// 'g' iniciar, 'x' paro, 'h' home, 'a' iniciar auto-sintonía, 'b' detener auto-sintonía,
// 'k' empujón de prueba (solo en balanceo)
void comando(char c);

void usarLQR(bool lqr);
bool ganancias(float kp, float ki, float kd);   // false si la auto-sintonía está corriendo
void gananciasSimulacion();                     // vuelve a las ganancias de parametros_sim.h
bool guardarGanancias();                        // en la flash; false si el motor está en marcha

// Copia en `out` las muestras de telemetría (50 Hz) con índice >= desde (como máximo `max`, las
// más recientes). Devuelve el índice de la próxima muestra, para pasarlo como `desde` la vez siguiente.
uint32_t historial(uint32_t desde, Muestra* out, uint32_t max, uint32_t* copiadas);

}  // namespace app

namespace web {
void iniciar();                 // crea la red WiFi y lanza el servidor (tarea en el núcleo 0)
const char* direccion();        // "192.168.4.1" o, si se conectó al WiFi de casa, también esa IP
}
