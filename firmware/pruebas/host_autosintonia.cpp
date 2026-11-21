// Prueba en el PC de la auto-sintonía del PID: simula el péndulo NO lineal (mismas ecuaciones que
// simulacion/modelo.py) con el PID y el sintonizador del firmware, cuantización del encoder,
// saturaciones y perturbaciones aleatorias.
//
// Compilar y correr (desde firmware/):
//   g++ -O2 -std=c++17 -Iinclude pruebas/host_autosintonia.cpp src/controlador.cpp src/autosintonia.cpp -o /tmp/autosint && /tmp/autosint
//
// Argumentos opcionales: factor de Kp, Ki, Kd de partida respecto a la simulación (ej. 0.6 1 0.7).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>

#include "autosintonia.h"
#include "config.h"
#include "controlador.h"
#include "parametros_sim.h"

namespace {
// Parámetros físicos de simulacion/parametros.py
constexpr double L = 0.30, r = 0.10, m = 0.05, g = 9.81, b = 0.001;
constexpr double l = L / 2, J0 = m * L * L / 3;
constexpr double CUENTA = 2 * M_PI / 4000;

struct Planta {
    double theta = 0, thetad = 0, alfa = 0.05, alfad = 0;
    void paso(double u, double dt, double perturb) {
        const double s = std::sin(alfa), co = std::cos(alfa);
        const double add = (m * g * l * s + J0 * s * co * thetad * thetad - m * l * r * co * u - b * alfad + perturb) / J0;
        theta += thetad * dt;
        thetad += u * dt;
        alfa += alfad * dt;
        alfad += add * dt;
    }
};
}  // namespace

int main(int argc, char** argv) {
    float f[3] = {1, 1, 1};
    for (int i = 0; i < 3 && i + 1 < argc; ++i) f[i] = std::strtof(argv[i + 1], nullptr);

    std::mt19937 rng(1);
    std::normal_distribution<double> ruido(0.0, 1.0);

    Planta p;
    ctrl::PID pid;
    pid.kp *= f[0];
    pid.ki *= f[1];
    pid.kd *= f[2];
    autosint::Sintonizador st;
    float v = 0;                 // velocidad comandada del brazo
    double thetaMax = 0, alfaMax = 0;
    const int SUB = 10;          // subpasos de integración por periodo de control
    bool iniciado = false;

    for (long tick = 0; tick < 200L * 400; ++tick) {
        const double t = tick * sim::TS;
        if (!iniciado && t > 2.0) {               // 2 s balanceando y luego se pulsa "auto-sintonía"
            st.iniciar(sim::TS, pid.kp, pid.ki, pid.kd);
            std::printf("t=%.1f inicio: kp=%.1f ki=%.1f kd=%.1f\n", t, pid.kp, pid.ki, pid.kd);
            iniciado = true;
        }
        // Medición como en el firmware: encoder cuantizado
        const float alfaMed = static_cast<float>(std::round(p.alfa / CUENTA) * CUENTA);
        ctrl::Estado x{static_cast<float>(p.theta), v, alfaMed, static_cast<float>(p.alfad)};
        if (std::fabs(x.alfa) > sim::ALFA_SEGURIDAD) {
            std::printf("t=%.2f CAIDA |alfa|=%.1f deg\n", t, x.alfa * 180 / M_PI);
            return 1;
        }
        if (std::fabs(x.theta) > sim::THETA_LIMITE) {
            std::printf("t=%.2f LIMITE DEL BRAZO\n", t);
            return 1;
        }
        if (st.activo()) {
            float gg[3] = {pid.kp, pid.ki, pid.kd};
            st.paso(x.alfa, x.alfad, gg);
            pid.kp = gg[0];
            pid.ki = gg[1];
            pid.kd = gg[2];
            if (!st.activo()) {
                std::printf("t=%.1f %s | pruebas=%d rondas=%d J: %.3g -> %.3g | kp=%.1f ki=%.1f kd=%.1f\n", t,
                            st.mensaje(), st.pruebas(), st.ronda(), st.jInicial(), st.jMejor(), pid.kp, pid.ki,
                            pid.kd);
                std::printf("max |theta|=%.0f deg, max |alfa| durante la prueba=%.1f deg\n", thetaMax * 180 / M_PI,
                            alfaMax * 180 / M_PI);
                return 0;
            }
        }
        float u = pid.calcular(x) + PID_KTH * x.theta + PID_KTHD * x.thetad;   // igual que main.cpp
        u = ctrl::limitarU(u, v);
        v += u * sim::TS;
        if (v > sim::W_MAX) v = sim::W_MAX;
        if (v < -sim::W_MAX) v = -sim::W_MAX;
        const double perturb = 2e-4 * ruido(rng);   // pequeños empujones (aire, vibración)
        for (int k = 0; k < SUB; ++k) p.paso(u, sim::TS / SUB, perturb);
        thetaMax = std::fmax(thetaMax, std::fabs(p.theta));
        if (iniciado) alfaMax = std::fmax(alfaMax, std::fabs(p.alfa));
        if (tick % 2000 == 0) std::printf("t=%5.1f theta=%7.1f deg  alfa=%6.2f deg  [%s]\n", t, p.theta * 180 / M_PI, p.alfa * 180 / M_PI, st.mensaje());
    }
    std::printf("no termino en el tiempo simulado\n");
    return 1;
}
