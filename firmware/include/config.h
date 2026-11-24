// Configuración de hardware y firmware. Los parámetros del modelo y las ganancias vienen de la
// simulación (parametros_sim.h, generado por simulacion/exportar_firmware.py).
#pragma once

#include <math.h>
#include "parametros_sim.h"

// ---------------- Pines (ver hardware/README.md) ----------------
constexpr int PIN_STEP = 25;     // A4988 STEP (debe ser GPIO < 32: se escribe por registro en la ISR)
constexpr int PIN_DIR = 26;      // A4988 DIR  (también < 32)
constexpr int PIN_EN = 27;       // A4988 ENABLE, activo en bajo
constexpr int PIN_ENC_A = 32;    // encoder fase A
constexpr int PIN_ENC_B = 33;    // encoder fase B

// ---------------- Motor y encoder ----------------
constexpr float PI_F = 3.14159265358979f;
constexpr int PASOS_POR_VUELTA = 3200;        // 200 pasos × microstepping 1/16
constexpr int CUENTAS_POR_VUELTA = 4000;      // 1000 PPR × 4 (cuadratura)
constexpr float RAD_POR_PASO = 2.0f * PI_F / PASOS_POR_VUELTA;
constexpr float RAD_POR_CUENTA = 2.0f * PI_F / CUENTAS_POR_VUELTA;

// Invertir si el sentido físico no coincide con la convención (ver modelado/README.md):
//   θ positivo = antihorario visto desde arriba; α positivo = hacia donde apunta +θ (tangencial).
constexpr bool DIR_INVERTIDA = false;         // true si al comandar +θ el brazo gira al revés
constexpr bool ENCODER_INVERTIDO = false;     // true si al inclinarse el péndulo hacia +θ, α baja

// ---------------- Generación de pulsos ----------------
constexpr int ISR_HZ = 20000;                 // frecuencia de la ISR del temporizador de pasos
constexpr float F_PASOS_MAX = 9000.0f;        // tope de pasos/s (la ISR da como máximo ISR_HZ/2)

// ---------------- Estimación y seguridad ----------------
constexpr float N_EST = 60.0f;                // polo del filtro de α̇ (swing-up y LQR) [rad/s]
constexpr float SW_TIMEOUT_S = 15.0f;         // si el swing-up no captura en este tiempo, se apaga

// ---------------- Centrado del brazo en modo PID ----------------
// El PID solo mira α, así que el brazo se va desplazando hasta chocar con el límite de ±180° (en la
// prueba de pruebas/host_autosintonia.cpp, en unos 35 s). Se suma u += KTH·θ + KTHD·θ̇, con el mismo
// signo que el LQR, para que vuelva despacio al centro. Con 8 y 8 ya se vuelve inestable.
constexpr float PID_KTH = 3.0f;               // [1/s²]
constexpr float PID_KTHD = 3.0f;              // [1/s]

// ---------------- Centrado del brazo en modo REF ----------------
// El algoritmo de referencia tampoco mira θ (allí lo frena un tope de 360°). Como su salida es una
// velocidad, el centrado equivalente al del modo PID es v += KTH·θ + KTHI·∫θ.
constexpr float REF_KTH = 3.0f;               // [1/s]
constexpr float REF_KTHI = 3.0f;              // [1/s²]

// ---------------- Empujón de prueba (botón EMPUJÓN de la web, comando k) ----------------
// Suma EMPUJON_U a u durante EMPUJON_T segundos estando en balanceo: una perturbación repetible para
// comparar ganancias. En simulación inclina el péndulo ~5° (el corte de seguridad es 20°).
constexpr float EMPUJON_U = 60.0f;            // [rad/s²]
constexpr float EMPUJON_T = 0.04f;            // [s]

// ---------------- WiFi (interfaz web) ----------------
// El ESP32 SIEMPRE crea su propia red: conectarse a ella y abrir http://192.168.4.1
constexpr const char* WIFI_NOMBRE = "Pendulo-ESP32";
constexpr const char* WIFI_CLAVE = "pendulo123";   // mínimo 8 caracteres
// Opcional: además se conecta al WiFi de tu casa, así la computadora no pierde internet. Abrir
// http://pendulo.local o la IP que imprime el Monitor Serie al arrancar. Dejar "" para no usarlo.
constexpr const char* WIFI_CASA_NOMBRE = "";
constexpr const char* WIFI_CASA_CLAVE = "";

// ---------------- Comunicación ----------------
constexpr unsigned long SERIAL_BAUD = 921600;
constexpr int TELEMETRIA_DIV = 4;             // 1 muestra de cada 4 del lazo de 200 Hz → 50 Hz
