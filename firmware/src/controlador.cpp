#include "controlador.h"

#include <math.h>

#include "parametros_sim.h"

namespace {

constexpr float PI_ = 3.14159265358979f;

float saturar(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

namespace ctrl {

float envolver(float angulo) {
    float a = fmodf(angulo + PI_, 2.0f * PI_);
    if (a < 0.0f) a += 2.0f * PI_;
    return a - PI_;
}

float limitarU(float u, float thetad) {
    u = saturar(u, -sim::U_MAX, sim::U_MAX);
    if (u > (sim::W_MAX - thetad) / sim::TS) u = (sim::W_MAX - thetad) / sim::TS;
    if (u < (-sim::W_MAX - thetad) / sim::TS) u = (-sim::W_MAX - thetad) / sim::TS;
    return u;
}

// ---------------- PID ----------------
PID::PID() : kp(sim::PID_KP), ki(sim::PID_KI), kd(sim::PID_KD), n(sim::PID_N) {}

void PID::reiniciar() {
    integral = 0.0f;
    alfaPrevio = 0.0f;
    deriv = 0.0f;
    inicializado = false;
}

float PID::calcular(const Estado& x) {
    const float alfa = x.alfa;                      // única medición usada: α (encoder del péndulo)
    if (!inicializado) {
        alfaPrevio = alfa;
        inicializado = true;
    }
    const float beta = n * sim::TS / (1.0f + n * sim::TS);   // filtro pasa-bajas de la derivada
    deriv += beta * ((alfa - alfaPrevio) / sim::TS - deriv);
    alfaPrevio = alfa;
    integral += alfa * sim::TS;
    if (ki > 0.0f) {                                // anti-windup: la parte integral no pasa de U_MAX
        const float lim = sim::U_MAX / ki;
        integral = saturar(integral, -lim, lim);
    }
    return kp * alfa + ki * integral + kd * deriv;
}

// ---------------- REF (algoritmo del proyecto de referencia) ----------------
float PIDRef::calcular(const Estado& x) {
    constexpr float GRADOS = 180.0f / PI_;
    const float e = x.alfa * GRADOS;                // error respecto a la vertical [°]
    integral = saturar(integral + e * sim::TS, -ref::INTEGRAL_MAX, ref::INTEGRAL_MAX);
    const float mover = kp * e + ki * integral + kd * x.alfad * GRADOS + bias;
    return saturar(mover, -ref::MOVE_MAX, ref::MOVE_MAX);
}

// ---------------- LQR ----------------
float lqr(const Estado& x) {
    return -(sim::LQR_K[0] * x.theta + sim::LQR_K[1] * x.thetad
             + sim::LQR_K[2] * x.alfa + sim::LQR_K[3] * x.alfad);
}

float funcionV(const Estado& x) {
    const float v[4] = {x.theta, x.thetad, x.alfa, x.alfad};
    float suma = 0.0f;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) suma += v[i] * sim::LQR_P[i][j] * v[j];
    return suma;
}

// ---------------- Swing-up ----------------
float swingup(const Estado& x) {
    // Energía normalizada: En = α̇²/(2a) + cosα - 1  (0 arriba en reposo, -2 colgando en reposo)
    const float energia = x.alfad * x.alfad / (2.0f * sim::a) + cosf(x.alfa) - 1.0f;
    const float error = sim::SW_E_OBJ - energia;    // > 0 falta energía (bombea), < 0 sobra (frena)
    const float s = x.alfad * cosf(x.alfa);
    const float signo = (s > 0.0f) ? 1.0f : (s < 0.0f ? -1.0f : 1.0f);   // si α̇ = 0 empuja para arrancar
    const float u = -sim::SW_U * saturar(sim::SW_KE * error, -1.0f, 1.0f) * signo;
    return u - sim::SW_KTH * x.theta - sim::SW_KW * x.thetad;
}

bool capturado(const Estado& x) {
    return fabsf(x.alfa) < sim::SW_ALFA_CAPTURA && funcionV(x) < sim::SW_V_CAPTURA;
}

}  // namespace ctrl
