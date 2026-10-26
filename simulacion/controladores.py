"""Controladores discretos: sin control, PID sobre α y LQR de 4 estados."""
import numpy as np
import control

import parametros as p
from modelo import matrices_lineales, envolver


class SinControl:
    """u = 0: el péndulo cae."""

    def calcular(self, x):
        return 0.0


class PID:
    """PID sobre α con derivada filtrada y anti-windup. Solo usa la medición de α.

    u = Kp·α + Ki·∫α·dt + Kd·α̇   (u > 0 acelera el brazo hacia +θ)
    """

    def __init__(self, kp=p.PID_KP, ki=p.PID_KI, kd=p.PID_KD, n=p.PID_N, ts=p.TS):
        self.kp, self.ki, self.kd, self.ts = kp, ki, kd, ts
        self.beta = n * ts / (1 + n * ts)      # coeficiente del filtro pasa-bajas de la derivada
        self.reiniciar()

    def reiniciar(self):
        self.integral = 0.0
        self.alfa_prev = None
        self.deriv = 0.0

    def calcular(self, x):
        alfa = x[2]                              # única medición usada: α (encoder del péndulo)
        if self.alfa_prev is None:
            self.alfa_prev = alfa
        self.deriv += self.beta * ((alfa - self.alfa_prev) / self.ts - self.deriv)
        self.alfa_prev = alfa
        self.integral += alfa * self.ts
        if self.ki > 0:                          # anti-windup: la parte integral no pasa de U_MAX
            lim = p.U_MAX / self.ki
            self.integral = float(np.clip(self.integral, -lim, lim))
        return self.kp * alfa + self.ki * self.integral + self.kd * self.deriv


def lqr_discreto(q=p.LQR_Q, r=p.LQR_R, ts=p.TS):
    """Devuelve (K, P) del LQR discreto: u = -K·x y V(x) = xᵀ·P·x (el modelo se discretiza con ZOH)."""
    A, B = matrices_lineales()
    sys_d = control.c2d(control.ss(A, B, np.eye(4), np.zeros((4, 1))), ts, method="zoh")
    K, P, _ = control.dlqr(sys_d.A, sys_d.B, q, r)
    return np.asarray(K).reshape(1, 4), np.asarray(P)


def ganancia_lqr(q=p.LQR_Q, r=p.LQR_R, ts=p.TS):
    """Calcula K del LQR discreto."""
    return lqr_discreto(q, r, ts)[0]


class LQR:
    """Realimentación completa de estados: u = -K·x con x = [θ, θ̇, α, α̇]."""

    def __init__(self, q=p.LQR_Q, r=p.LQR_R):
        self.K = ganancia_lqr(q, r)

    def calcular(self, x):
        return float(-(self.K @ np.asarray(x))[0])


class SwingUp:
    """Levanta el péndulo desde abajo por energía y entrega el control a `balanceador` (PID o LQR).

    Máquina de estados:  'swingup' → (V(x) = xᵀPx pequeño: el LQR puede atrapar) → 'balanceo'.
    En 'balanceo' se aplican la seguridad de |α| > 20° y los límites del balanceador.
    """

    def __init__(self, balanceador):
        self.balanceador = balanceador
        self.P = lqr_discreto()[1]                  # define la región donde el LQR puede atrapar
        self.reiniciar()

    def reiniciar(self):
        self.modo = "swingup"
        self.t_captura = None
        self.n = 0
        if hasattr(self.balanceador, "reiniciar"):
            self.balanceador.reiniciar()

    def calcular(self, x):
        xw = np.array(x, dtype=float)
        xw[2] = envolver(xw[2])                     # α en (-π, π]
        if (self.modo == "swingup" and abs(xw[2]) < p.SW_ALFA_CAPTURA
                and xw @ self.P @ xw < p.SW_V_CAPTURA):
            self.modo = "balanceo"
            self.t_captura = self.n * p.TS
            if hasattr(self.balanceador, "reiniciar"):
                self.balanceador.reiniciar()
        self.n += 1
        if self.modo == "balanceo":
            return self.balanceador.calcular(xw)

        # Energía del péndulo normalizada: En = J0·α̇²/(2·m·g·l) + cosα - 1  (0 arriba, -2 abajo)
        energia = p.J0 * xw[3] ** 2 / (2 * p.m * p.g * p.l) + np.cos(xw[2]) - 1.0
        error = p.SW_E_OBJ - energia                # > 0 falta energía (bombea), < 0 sobra (frena)
        signo = np.sign(xw[3] * np.cos(xw[2])) or 1.0   # si α̇ = 0, empuja para arrancar
        u = -p.SW_U * np.clip(p.SW_KE * error, -1.0, 1.0) * signo
        return u - p.SW_KTH * xw[0] - p.SW_KW * xw[1]
