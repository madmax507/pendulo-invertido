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

// LQR de 4 estados: u = -K·x con x = [θ, θ̇, α, α̇] (K de la simulación)
float lqr(const Estado& x);

// V(x) = xᵀ·P·x: pequeño = el LQR puede atrapar el péndulo desde ese estado
float funcionV(const Estado& x);

// Swing-up por energía (levanta el péndulo desde abajo)
float swingup(const Estado& x);
bool capturado(const Estado& x);               // ¿ya se puede pasar a balanceo?

}  // namespace ctrl
