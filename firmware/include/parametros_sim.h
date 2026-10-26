// ARCHIVO GENERADO por simulacion/exportar_firmware.py — NO editar a mano.
// Fuente de verdad: simulacion/parametros.py. Para actualizarlo: python exportar_firmware.py
#pragma once

namespace sim {

constexpr float a = 49.05f;  // coeficiente del modelo lineal 3g/(2L) [1/s²]; la energía normalizada es α̇²/(2a) + cosα - 1
constexpr float FS = 200.0f;  // frecuencia del lazo de control [Hz]
constexpr float TS = 0.005f;  // periodo de muestreo [s]
constexpr float U_MAX = 120.0f;  // aceleración máxima del brazo [rad/s²]
constexpr float W_MAX = 15.0f;  // velocidad máxima del brazo [rad/s]
constexpr float ALFA_SEGURIDAD = 0.34906585f;  // motor apagado si |α| lo supera en modo balanceo [rad]
constexpr float THETA_LIMITE = 3.14159265f;  // límite del brazo ±θ [rad]
constexpr float PID_KP = 300.0f;
constexpr float PID_KI = 100.0f;
constexpr float PID_KD = 28.0f;
constexpr float PID_N = 20.0f;  // polo del filtro de la derivada [rad/s]
constexpr float SW_U = 60.0f;  // swing-up: empuje máximo [rad/s²]
constexpr float SW_E_OBJ = 0.0f;  // swing-up: energía objetivo normalizada
constexpr float SW_KE = 4.0f;  // swing-up: ganancia del error de energía
constexpr float SW_KTH = 80.0f;  // swing-up: centrado del brazo (posición)
constexpr float SW_KW = 2.0f;  // swing-up: amortiguación del brazo (velocidad)
constexpr float SW_V_CAPTURA = 8000.0f;  // captura: V(x) = xᵀPx menor que este valor
constexpr float SW_ALFA_CAPTURA = 0.34906585f;  // captura: |α| menor que este valor [rad]

// Ganancia del LQR discreto: u = -K·x con x = [θ, θ̇, α, α̇]
constexpr float LQR_K[4] = {-13.4300912f, -10.7814933f, -456.764688f, -61.7886909f};

// P de la ecuación de Riccati: V(x) = xᵀ·P·x define la región de captura del LQR
constexpr float LQR_P[4][4] = {
    {1605.57261f, 540.451922f, 9956.93074f, 1363.89544f},
    {540.451922f, 331.518507f, 6469.03015f, 888.492468f},
    {9956.93074f, 6469.03015f, 167710.883f, 22400.8927f},
    {1363.89544f, 888.492468f, 22400.8927f, 3057.28434f},
};

}  // namespace sim
