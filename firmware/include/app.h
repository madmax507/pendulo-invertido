// Interfaz entre el lazo de control (main.cpp) y las interfaces de usuario (Serial y web.cpp).
// Todas las funciones se pueden llamar desde otra tarea: no bloquean el lazo de 200 Hz.
#pragma once

#include <stdint.h>

namespace app {

struct Muestra {
    uint32_t t_ms;
    uint8_t modo;               // 0 = ESPERA, 1 = SWINGUP, 2 = BALANCEO, 3 = FALLO, 4 = PRUEBA
    uint8_t evento;             // 1 = en esta muestra empezó un empujón de prueba
    float alfa, alfad, theta, thetad, u, f_pasos;
};

struct Resumen {
    uint8_t modo;
    const char* nombreModo;
    const char* falla;
    uint8_t control;            // 0 = REF, 1 = PID, 2 = LQR
    float kp, ki, kd;           // del controlador activo (REF o PID)
    float bias;                 // solo REF
    bool invEnc;                // sentido del encoder invertido
    uint32_t sobretiempos;
    // Auto-sintonía
    uint8_t autoFase;           // 0 = inactivo, 1 = probando, 2 = terminado, 3 = abortado
    int autoRonda, autoPruebas;
    float autoJ0, autoJ;        // costo con las ganancias de partida y el mejor encontrado
    const char* autoMensaje;
};

Resumen resumen();

// 'g' iniciar, 'x' paro, 'h' home, 'a' iniciar auto-sintonía, 'b' detener auto-sintonía,
// 'k' empujón de prueba (solo en balanceo), 't' prueba de motor (solo parado)
void comando(char c);

bool invertirEncoder();                         // cambia el signo de α y lo guarda; solo con el motor parado
void usarControl(uint8_t control);              // 0 = REF, 1 = PID, 2 = LQR
// Ganancias del controlador activo; false si la auto-sintonía está corriendo o hay negativos
bool ganancias(float kp, float ki, float kd, float bias);
void gananciasPorDefecto();                     // REF: las del proyecto de referencia; PID: las de la simulación
bool guardarGanancias();                        // en la flash; false si el motor está en marcha

// Copia en `out` las muestras de telemetría (50 Hz) con índice >= desde (como máximo `max`, las
// más recientes). Devuelve el índice de la próxima muestra, para pasarlo como `desde` la vez siguiente.
uint32_t historial(uint32_t desde, Muestra* out, uint32_t max, uint32_t* copiadas);

}  // namespace app

namespace web {
void iniciar();                 // crea la red WiFi y lanza el servidor (tarea en el núcleo 0)
const char* direccion();        // "192.168.4.1" o, si se conectó al WiFi de casa, también esa IP
}
