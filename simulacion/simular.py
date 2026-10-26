"""Corre los casos (sin control, PID, LQR y swing-up desde abajo), guarda las gráficas y verifica.

Casos:
  A) Balanceo cerca de la vertical (α₀ = 3°): sin control, PID y LQR.
  B) Desde abajo (péndulo colgando, α₀ = 180°): swing-up por energía y, al capturarlo, PID o LQR.

Uso:  python simular.py            # gráficas PNG + GIFs en resultados/
      python simular.py --sin-gif  # solo gráficas y verificación (más rápido)
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import parametros as p
from modelo import matrices_lineales, simular, envolver
from controladores import SinControl, PID, LQR, SwingUp, ganancia_lqr

SALIDA = Path(__file__).parent / "resultados"
ETIQUETAS = {"ok": "estable", "caida": "cayó (|α| fuera de rango)", "limite_brazo": "brazo en el límite ±180°",
             "sin_captura": "no logró levantarlo"}


def alfa_grados(res):
    """α en grados, continuo (sin saltos de ±180°) y referido a la vertical si el péndulo terminó arriba."""
    a = np.unwrap(res["x"][:, 2])
    return np.degrees(a - 2 * np.pi * np.round(a[-1] / (2 * np.pi)))


def graficar_comparacion(res_pid, res_lqr, ruta, titulo, desde_abajo=False):
    """α, θ y u vs tiempo para PID y LQR."""
    fig, ejes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for res, nombre, color in [(res_pid, "PID sobre α", "tab:orange"), (res_lqr, "LQR 4 estados", "tab:blue")]:
        t = res["t"]
        ejes[0].plot(t, alfa_grados(res), color=color, label=nombre)
        ejes[1].plot(t, np.degrees(res["x"][:, 0]), color=color, label=nombre)
        ejes[2].step(t, res["u"], where="post", color=color, label=nombre)
        if desde_abajo and res["t_captura"] is not None:
            for e in ejes:
                e.axvline(res["t_captura"], color=color, ls="--", lw=0.8)
    ejes[0].set_ylabel("α [°]"); ejes[1].set_ylabel("θ [°]"); ejes[2].set_ylabel("u = θ̈ [rad/s²]")
    ejes[2].set_xlabel("tiempo [s]")
    if not desde_abajo:
        ejes[0].axhline(np.degrees(p.ALFA_SEGURIDAD), color="r", ls=":", lw=1)
        ejes[0].axhline(-np.degrees(p.ALFA_SEGURIDAD), color="r", ls=":", lw=1, label="límite de seguridad")
    else:
        ejes[1].axhline(180, color="r", ls=":", lw=1, label="límite del brazo ±180°")
        ejes[1].axhline(-180, color="r", ls=":", lw=1)
        ejes[0].text(0.01, 0.05, "línea punteada: swing-up → balanceo", transform=ejes[0].transAxes, fontsize=8)
    ejes[2].axhline(p.U_MAX, color="gray", ls="--", lw=1, label="saturación")
    ejes[2].axhline(-p.U_MAX, color="gray", ls="--", lw=1)
    for e in ejes:
        e.grid(alpha=0.3)
        e.legend(loc="upper right", fontsize=8)
    fig.suptitle(titulo)
    fig.tight_layout()
    fig.savefig(ruta, dpi=130)
    plt.close(fig)


def graficar_sin_control(res, ruta):
    fig, ax = plt.subplots(figsize=(7, 3.5))
    ax.plot(res["t"], np.degrees(res["x"][:, 2]), color="tab:red")
    ax.set_xlabel("tiempo [s]"); ax.set_ylabel("α [°]"); ax.grid(alpha=0.3)
    ax.set_title("Sin control: el péndulo cae (polo inestable ≈ +6.7 s⁻¹)")
    fig.tight_layout()
    fig.savefig(ruta, dpi=130)
    plt.close(fig)


def estado_final_ok(res):
    x = res["x"]
    return (res["estado"] == "ok" and np.degrees(abs(envolver(x[-1, 2]))) < 0.1
            and abs(x[-1, 0]) < 0.05 and abs(x[-1, 1]) < 0.05)


def verificar(res_sin, res_lqr, res_sw_lqr):
    """Comprobaciones automáticas. Devuelve (fallos, polos)."""
    import control
    fallos = []
    A, B = matrices_lineales()
    K = ganancia_lqr()
    sd = control.c2d(control.ss(A, B, np.eye(4), np.zeros((4, 1))), p.TS, method="zoh")
    polos = np.linalg.eigvals(sd.A - sd.B @ K)
    if not np.all(np.abs(polos) < 1):
        fallos.append(f"polos LQR fuera del círculo unitario: {np.abs(polos)}")
    if res_sin["estado"] == "ok":
        fallos.append("sin control debería caer")
    if not estado_final_ok(res_lqr):
        fallos.append(f"LQR (cerca de la vertical) no convergió: {res_lqr['estado']}")
    if not estado_final_ok(res_sw_lqr):
        fallos.append(f"swing-up + LQR no estabilizó desde abajo: {res_sw_lqr['estado']}")
    # Robustez del swing-up: otras condiciones iniciales y menor aceleración disponible
    for nombre, a0, um in [("α₀ = 180° − 6°", np.pi - 0.1, None), ("α₀ = 180° + 6°", np.pi + 0.1, None),
                           ("u limitada a 80 rad/s²", np.pi, 80.0)]:
        r = simular(SwingUp(LQR()), x0=[0, 0, a0, 0], t_final=p.T_FINAL_SWINGUP, u_max=um)
        print(f"  robustez swing-up ({nombre}): {ETIQUETAS[r['estado']]}"
              + (f", captura a los {r['t_captura']:.2f} s" if r["t_captura"] is not None else ""))
        if not estado_final_ok(r):
            fallos.append(f"swing-up no robusto: {nombre} → {r['estado']}")
    return fallos, polos


def resumen(nombre, res):
    x, u = res["x"], res["u"]
    cap = f"  captura: {res['t_captura']:.2f} s" if res["t_captura"] is not None else ""
    print(f"{nombre:<18} {ETIQUETAS[res['estado']]:<26} "
          f"|α_final| = {np.degrees(abs(envolver(x[-1, 2]))):7.4f}°  θ_final = {np.degrees(x[-1, 0]):7.2f}°  "
          f"|θ|_max = {np.degrees(np.abs(x[:, 0]).max()):6.1f}°  |u|_max = {np.abs(u).max():6.1f} rad/s²{cap}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sin-gif", action="store_true", help="no generar los GIF")
    args = ap.parse_args()
    SALIDA.mkdir(exist_ok=True)

    print("Simulando (modelo no lineal, control discreto a 200 Hz)...")
    print("\nA) Cerca de la vertical (α₀ = 3°):")
    res_sin = simular(SinControl(), seguridad=False, t_final=2.0)
    res_pid = simular(PID())
    res_lqr = simular(LQR())
    for n, r in [("Sin control", res_sin), ("PID", res_pid), ("LQR", res_lqr)]:
        resumen(n, r)
    print("K del LQR (u = -K·x, x = [θ, θ̇, α, α̇]):", np.round(ganancia_lqr(), 3))

    print("\nB) Desde abajo (péndulo colgando, α₀ = 180°):")
    res_sw_pid = simular(SwingUp(PID()), x0=p.X0_ABAJO, t_final=p.T_FINAL_SWINGUP)
    res_sw_lqr = simular(SwingUp(LQR()), x0=p.X0_ABAJO, t_final=p.T_FINAL_SWINGUP)
    resumen("Swing-up + PID", res_sw_pid)
    resumen("Swing-up + LQR", res_sw_lqr)

    graficar_sin_control(res_sin, SALIDA / "sin_control.png")
    graficar_comparacion(res_pid, res_lqr, SALIDA / "comparacion_pid_lqr.png",
                         f"Balanceo: PID vs LQR (control discreto a {p.FS:.0f} Hz, α₀ = {np.degrees(p.X0[2]):.1f}°)")
    graficar_comparacion(res_sw_pid, res_sw_lqr, SALIDA / "swingup_pid_lqr.png",
                         "Desde abajo: swing-up por energía + PID / LQR", desde_abajo=True)
    print(f"\nGráficas guardadas en {SALIDA}")

    if not args.sin_gif:
        from animacion import crear_gif
        t_fin = res_sw_lqr["t_captura"] + 3.0 if res_sw_lqr["t_captura"] is not None else None
        crear_gif(res_sw_lqr, SALIDA / "animacion_swingup_lqr.gif", "Swing-up desde abajo + LQR", t_max=t_fin)
        crear_gif(res_sin, SALIDA / "animacion_sin_control.gif", "Sin control")
        print("GIFs guardados.")

    print("\nVerificación:")
    fallos, polos = verificar(res_sin, res_lqr, res_sw_lqr)
    print("Polos del LQR en lazo cerrado (|z|):", np.round(np.abs(polos), 4))
    if fallos:
        print("VERIFICACIÓN FALLIDA:\n  - " + "\n  - ".join(fallos))
        sys.exit(1)
    print("VERIFICACIÓN OK: el LQR estabiliza cerca de la vertical y el swing-up + LQR lo levanta desde abajo.")


if __name__ == "__main__":
    main()
