// Lógica de control (PID, LQR y swing-up). No depende de Arduino: refleja simulacion/controladores.py.
#pragma once

namespace ctrl {

// Estado medido/estimado. α está envuelto a (-π, π]: 0 = vertical hacia arriba, ±π = colgando.
struct Estado {
    float theta;    // ángulo del brazo [rad] (contando pasos)
    float thetad;   // velocidad del brazo [rad/s] (la comandada, integrando u)
    float alfa;     // ángulo del péndulo [rad] (encoder)
    float alfad;    // velocidad del péndulo [rad/s] (derivada filtrada del encoder)
};

float envolver(float angulo);                  // lleva un ángulo a (-π, π]
float limitarU(float u, float thetad);         // satura u y evita pasar W_MAX (igual que modelo.limitar_u)

// PID sobre α con derivada filtrada y anti-windup. u = Kp·α + Ki·∫α + Kd·α̇
struct PID {
    float kp, ki, kd, n;
    float integral = 0.0f;
    float alfaPrevio = 0.0f;
    float deriv = 0.0f;
    bool inicializado = false;

    PID();
    void reiniciar();
    float calcular(const Estado& x);
};

// Control "REF": el algoritmo del proyecto de referencia (Arduino UNO Q Inverted Pendulum PID UI,
// mismo encoder, motor y driver). Trabaja en GRADOS y su salida es cuánto se mueve el brazo en cada
// ciclo del lazo (una velocidad), no una aceleración:
//     move_deg = Kp·α + Ki·∫α + Kd·α̇ + bias      (α en °, ∫α en °·s, α̇ en °/s)
// Por eso sus ganancias son tan pequeñas: su Ki hace el trabajo de nuestro Kp y su Kp el de nuestro Kd
// (con el lazo a 200 Hz, Ki = 2 ≈ Kp 400 y Kp = 0.09 ≈ Kd 18 en unidades de aceleración).
namespace ref {
constexpr float KP = 0.09f;             // ganancias por defecto del proyecto de referencia
constexpr float KI = 2.0f;
constexpr float KD = 0.0f;
constexpr float BIAS = 0.0f;
constexpr float MOVE_MAX = 20.0f;       // tope de movimiento por ciclo [°] (igual que la referencia)
constexpr float INTEGRAL_MAX = 2000.0f; // anti-windup [°·s] (igual que la referencia)
}  // namespace ref

struct PIDRef {
    float kp = ref::KP, ki = ref::KI, kd = ref::KD, bias = ref::BIAS;
    float integral = 0.0f;

    void reiniciar() { integral = 0.0f; }
    // Devuelve move_deg: grados que debe avanzar el brazo en este ciclo
    float calcular(const Estado& x);
};

// LQR de 4 estados: u = -K·x con x = [θ, θ̇, α, α̇] (K de la simulación)
float lqr(const Estado& x);

// V(x) = xᵀ·P·x: pequeño = el LQR puede atrapar el péndulo desde ese estado
float funcionV(const Estado& x);

// Swing-up por energía (levanta el péndulo desde abajo)
float swingup(const Estado& x);
bool capturado(const Estado& x);               // ¿ya se puede pasar a balanceo?

}  // namespace ctrl
