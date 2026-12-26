// Configuración del montaje y límites de seguridad.
// Pines, micropasos y encoder: los mismos de furuta_pid.ino y pendulo_invertido.
#pragma once

#include <stdint.h>

// ---------------- Pines ----------------
constexpr int PIN_STEP = 25;    // A4988 STEP (GPIO < 32: se escribe por registro en la ISR)
constexpr int PIN_DIR = 26;     // A4988 DIR  (GPIO < 32)
constexpr int PIN_EN = 27;      // A4988 ENABLE, activo en BAJO
constexpr int PIN_ENC_A = 32;   // encoder fase A (pull-up de 2.2k a 3V3)
constexpr int PIN_ENC_B = 33;   // encoder fase B (pull-up de 2.2k a 3V3)

// ---------------- Motor y encoder ----------------
constexpr int PASOS_POR_VUELTA = 3200;      // 200 pasos x 1/16 (MS1 = MS2 = MS3 = 3V3)
constexpr int CUENTAS_POR_VUELTA = 4000;    // 1000 P/R x 4 (cuadratura)

// Signos iniciales (los de furuta_pid.ino). Se pueden cambiar sin recompilar
// desde MATLAB; el ESP32 los guarda en su memoria.
constexpr bool ENCODER_INVERTIDO_INICIAL = false;
constexpr bool MOTOR_INVERTIDO_INICIAL = false;

// ---------------- Lazo de control ----------------
constexpr uint32_t PERIODO_MS = 5;                  // 200 Hz
constexpr float TS = PERIODO_MS / 1000.0f;          // [s]
constexpr float TAU_DERIVADA_S = 0.010f;            // filtro de la derivada (furuta_pid)

// ---------------- Límites (furuta_pid.ino) ----------------
constexpr float VEL_MAX = 360.0f;          // velocidad máxima del brazo [°/s]
constexpr float ACEL_MAX = 5000.0f;        // aceleración máxima = salida del PID [°/s²]
constexpr float LIMITE_BRAZO = 270.0f;     // recorrido del brazo ± [°] (protege el cable)

// ---------------- Arranque y seguridad ----------------
constexpr float CAPTURA_ANGULO = 8.0f;          // arranca solo si |ángulo| < esto [°]
constexpr float CAPTURA_VELOCIDAD = 60.0f;      // y se mueve más lento que esto [°/s]
constexpr uint32_t CAPTURA_MS = 100;            // durante este tiempo
constexpr float ANGULO_CAIDA = 20.0f;           // se apaga si |ángulo| > esto [°]
constexpr uint32_t TIEMPO_SIN_COMUNICACION_MS = 500;

// ---------------- Swing-up (levantar el péndulo desde abajo) ----------------
// Control por energía, como en pendulo_invertido, ajustado en simulación para este montaje.
// g / longitud equivalente [1/s²] = (2π / periodo colgando)². Es solo el valor de fábrica:
// se mide con "Medir periodo" o se escribe desde MATLAB, y el ESP32 lo guarda en su memoria.
// Medido con las pruebas de swing-up del 05/12/2026 sin masa: ~91
// (el cálculo teórico para una varilla de 13.5 cm daba 109 y hacía que el péndulo diera vueltas sin parar).
constexpr float ENERGIA_A = 91.0f;
constexpr float ENERGIA_A_MIN = 20.0f;          // valores aceptados (periodo de 1.4 s a 0.31 s)
constexpr float ENERGIA_A_MAX = 400.0f;
constexpr float LEVANTAR_FUERZA_INICIAL = 4000.0f;   // empuje [°/s²]; se cambia desde MATLAB
constexpr float LEVANTAR_KE = 12.0f;             // cuánto del empuje según la energía que falta
constexpr float LEVANTAR_ENERGIA_OBJ = 0.05f;    // 0 = justo la energía para llegar arriba (un poco más compensa pérdidas)
constexpr float LEVANTAR_BRAZO_POS = 25.0f;     // devuelve el brazo al centro [1/s²]
constexpr float LEVANTAR_BRAZO_VEL = 1.0f;      // [1/s]
constexpr float LEVANTAR_TIEMPO_MAX_S = 30.0f;  // si no logra capturar, se apaga
// Calma: el swing-up le QUITA energía hasta que el péndulo oscile abajo y el brazo vuelva al centro,
// y después vuelve a subirlo. Se usa al caerse (recuperación) y si da vueltas sin poder atraparlo.
// En simulación: recupera tras un golpe ~93 % y sube desde abajo ~99 % con la masa original.
constexpr float CALMA_ENERGIA = -1.2f;          // energía a la que se considera calmado (-2 = quieto abajo)
constexpr float CALMA_TIEMPO_MAX_S = 6.0f;      // como mucho, calma durante este tiempo
constexpr float LEVANTAR_RECALMAR_S = 6.0f;     // si bombea este tiempo sin atraparlo, vuelve a calmar
// Captura: pasa al PID cuando |alfa| < ANGULO, |velocidad| < VELOCIDAD y
// |alfa + PREDICCION_S·velocidad| < PREDICCION_MAX
constexpr float LEVANTAR_CAPTURA_ANGULO = 8.0f;       // [°]
constexpr float LEVANTAR_CAPTURA_VELOCIDAD = 600.0f;   // [°/s]
constexpr float LEVANTAR_PREDICCION_S = 0.08f;
constexpr float LEVANTAR_PREDICCION_MAX = 9.0f;        // [°] (con 12, las capturas a más de 10° se caían)
// Tras capturar, el centro del brazo del PID empieza donde está y vuelve a 0 a este ritmo
// (0 = centrar de inmediato)
constexpr float LEVANTAR_REGRESO_BRAZO = 30.0f;         // [°/s]

// ---------------- Medición del periodo (ENERGIA_A cuando cambian masa o inercia) ----------------
// El brazo se queda quieto con el motor encendido; el péndulo oscila colgando y se cronometran
// MEDIR_PERIODOS periodos completos. Se corrige por amplitud y se calcula A = (2π / T)².
constexpr int MEDIR_PERIODOS = 6;
constexpr float MEDIR_HISTERESIS = 1.0f;        // [°] para no contar el ruido del encoder como cruces
constexpr float MEDIR_AMPLITUD_MIN = 3.0f;      // [°] si oscila menos, vuelve a empezar
constexpr float MEDIR_AMPLITUD_MAX = 40.0f;     // [°] si oscila más, espera a que baje
constexpr float MEDIR_TIEMPO_MAX_S = 30.0f;     // si no lo logra, se apaga

// ---------------- Prueba de motor (para verificar signos) ----------------
constexpr float PRUEBA_VELOCIDAD = 30.0f;   // [°/s] durante 1 s = +30°, pausa 2 s y regresa

// ---------------- Pulsos STEP ----------------
constexpr int ISR_HZ = 20000;               // frecuencia del temporizador de pasos
// Si el lazo de control deja de actualizar la velocidad este tiempo, la ISR corta los pulsos.
constexpr uint32_t ISR_VIGILANCIA_TICKS = ISR_HZ / 20;   // 50 ms

// ---------------- Comunicación ----------------
constexpr unsigned long BAUDIOS = 921600;
constexpr uint32_t DIVISOR_TELEMETRIA_REPOSO = 10;       // en reposo envía a 20 Hz; en marcha a 200 Hz
