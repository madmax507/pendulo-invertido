"""Animación matplotlib del péndulo: vista superior y vista lateral, exportada como GIF."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

import parametros as p
from modelo import envolver


def crear_gif(res, ruta, titulo="", fps=25, t_max=None):
    """Crea un GIF a partir del resultado de modelo.simular(). t_max recorta la duración [s]."""
    t, x = res["t"], res["x"]
    if t_max is not None:
        n = int(np.searchsorted(t, t_max))
        t, x = t[:n], x[:n]
    t_cap = res.get("t_captura")
    paso = max(1, int(round(p.FS / fps)))          # submuestreo: de 200 Hz a ~fps cuadros/s
    idx = np.arange(0, len(t), paso)

    fig, (ax_s, ax_l) = plt.subplots(1, 2, figsize=(8, 4.2), dpi=80)
    lim = p.r + p.L + 0.03

    # Vista superior (plano horizontal): se ve el brazo y la proyección de la varilla
    ax_s.set_title("Vista superior")
    ax_s.set_xlim(-lim, lim); ax_s.set_ylim(-lim, lim); ax_s.set_aspect("equal")
    ax_s.add_patch(plt.Circle((0, 0), p.r, fill=False, ls=":", color="gray"))
    ax_s.plot(0, 0, "ko")
    brazo_s, = ax_s.plot([], [], "b-", lw=4, label="brazo")
    vari_s, = ax_s.plot([], [], "r-", lw=3, label="péndulo (proyección)")

    # Vista lateral (plano x-z, mirando a lo largo de y)
    ax_l.set_title("Vista lateral")
    ax_l.set_xlim(-lim, lim); ax_l.set_ylim(-p.L - 0.03, p.L + 0.03); ax_l.set_aspect("equal")
    ax_l.axhline(0, color="gray", lw=0.8)
    ax_l.plot(0, 0, "ko")
    brazo_l, = ax_l.plot([], [], "b-", lw=4)
    vari_l, = ax_l.plot([], [], "r-", lw=3)
    texto = fig.text(0.5, 0.02, "", ha="center")
    fig.suptitle(titulo)
    ax_s.legend(loc="upper right", fontsize=7)

    def dibujar(i):
        th, al = x[i, 0], x[i, 2]
        # Vectores unitarios: radial e_r = (cosθ, sinθ), tangencial e_t = (-sinθ, cosθ)
        px, py = p.r * np.cos(th), p.r * np.sin(th)                     # pivote del péndulo
        tx = px - p.L * np.sin(al) * np.sin(th)                         # extremo de la varilla
        ty = py + p.L * np.sin(al) * np.cos(th)
        brazo_s.set_data([0, px], [0, py])
        vari_s.set_data([px, tx], [py, ty])
        brazo_l.set_data([0, px], [0, 0])
        vari_l.set_data([px, tx], [0, p.L * np.cos(al)])
        modo = "" if t_cap is None and "swing" not in titulo.lower() else (
            "   [swing-up]" if t_cap is None or t[i] < t_cap else "   [balanceo]")
        texto.set_text(f"t = {t[i]:.2f} s   α = {np.degrees(envolver(al)):6.1f}°   θ = {np.degrees(th):6.1f}°{modo}")
        return brazo_s, vari_s, brazo_l, vari_l, texto

    ani = FuncAnimation(fig, lambda k: dibujar(idx[k]), frames=len(idx), blit=False)
    ani.save(ruta, writer=PillowWriter(fps=fps))
    plt.close(fig)
