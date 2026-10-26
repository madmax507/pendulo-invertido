"""Modelo no lineal, modelo lineal y lazo de simulación discreto del péndulo."""
import numpy as np
from scipy.integrate import solve_ivp

import parametros as p


def matrices_lineales():
    """Devuelve (A, B) del modelo linealizado, x = [θ, θ̇, α, α̇]."""
    A = np.array([[0, 1, 0, 0],
                  [0, 0, 0, 0],
                  [0, 0, 0, 1],
                  [0, 0, p.a, -p.c]], dtype=float)
    B = np.array([[0], [1], [0], [-p.k]], dtype=float)
    return A, B


def derivadas(t, x, u):
    """Modelo NO lineal:  ẋ = f(x, u)  con u = θ̈ constante en el intervalo."""
    _, theta_d, alfa, alfa_d = x
    s, co = np.sin(alfa), np.cos(alfa)
    alfa_dd = (p.m * p.g * p.l * s
               + p.J0 * s * co * theta_d**2
               - p.m * p.l * p.r * co * u
               - p.b * alfa_d) / p.J0
    return [theta_d, u, alfa_d, alfa_dd]


def envolver(angulo):
    """Lleva un ángulo a (-π, π]; α = 0 es la vertical hacia arriba y α = π es colgando."""
    return (angulo + np.pi) % (2 * np.pi) - np.pi


def limitar_u(u, theta_d, ts=p.TS):
    """Satura la aceleración y evita que la velocidad del brazo supere W_MAX."""
    u = float(np.clip(u, -p.U_MAX, p.U_MAX))
    u = min(u, (p.W_MAX - theta_d) / ts)
    u = max(u, (-p.W_MAX - theta_d) / ts)
    return u


def simular(controlador, x0=None, t_final=p.T_FINAL, seguridad=True, u_max=None):
    """Simula el modelo no lineal con control discreto (retención de orden cero a FS).

    controlador.calcular(x) -> u  (se llama una vez por periodo TS)
    seguridad=True aplica las protecciones del firmware: se detiene si |θ| > 180° o, en modo balanceo,
    si |α| > 20°. Un controlador con swing-up expone `modo` ('swingup' | 'balanceo'): en swing-up
    el corte por α no aplica (el péndulo tiene que recorrer todo el rango).

    Devuelve un dict con t, x (N+1,4), u (N+1,), 'estado' ('ok' | 'caida' | 'limite_brazo' |
    'sin_captura') y 't_captura' (instante en que pasó de swing-up a balanceo, o None).
    """
    x = np.array(p.X0 if x0 is None else x0, dtype=float)
    n = int(round(t_final / p.TS))
    t = np.arange(n + 1) * p.TS
    xs = np.zeros((n + 1, 4))
    us = np.zeros(n + 1)
    xs[0] = x
    estado, t_fallo, n_valido = "ok", None, n
    if hasattr(controlador, "reiniciar"):
        controlador.reiniciar()

    for i in range(n):
        u = limitar_u(controlador.calcular(x), x[1])
        if u_max is not None:
            u = float(np.clip(u, -u_max, u_max))
        us[i] = u
        sol = solve_ivp(derivadas, (0, p.TS), x, args=(u,), rtol=1e-9, atol=1e-11)
        x = sol.y[:, -1]
        xs[i + 1] = x
        en_balanceo = getattr(controlador, "modo", "balanceo") == "balanceo"
        if seguridad and en_balanceo and abs(envolver(x[2])) > p.ALFA_SEGURIDAD:
            estado, t_fallo, n_valido = "caida", t[i + 1], i + 1
            break
        if seguridad and abs(x[0]) > p.THETA_LIMITE:
            estado, t_fallo, n_valido = "limite_brazo", t[i + 1], i + 1
            break
        if not seguridad and abs(x[2]) > np.pi and not hasattr(controlador, "modo"):       # sin control: cortar cuando ya cayó
            estado, t_fallo, n_valido = "caida", t[i + 1], i + 1
            break

    if estado == "ok" and getattr(controlador, "modo", "balanceo") == "swingup":
        estado = "sin_captura"          # terminó el tiempo y nunca llegó a la zona de captura
    n_valido += 1
    return {"t": t[:n_valido], "x": xs[:n_valido], "u": us[:n_valido], "estado": estado,
            "t_fallo": t_fallo, "t_captura": getattr(controlador, "t_captura", None)}
