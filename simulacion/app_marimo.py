"""Notebook interactivo (marimo + plotly) para explorar PID vs LQR.

Ejecutar:  marimo edit app_marimo.py      (editor)
           marimo run app_marimo.py       (solo la interfaz, sin código)
"""
import marimo

__generated_with = "0.25.2"
app = marimo.App(width="medium")


@app.cell
def _():
    import marimo as mo
    import numpy as np
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    import parametros as p
    from modelo import simular
    from controladores import PID, LQR, SwingUp, ganancia_lqr

    return LQR, PID, SwingUp, ganancia_lqr, go, make_subplots, mo, np, p, simular


@app.cell
def _(mo):
    mo.md(
        r"""
        # Péndulo invertido rotatorio — PID vs LQR

        Modelo **no lineal**, control **discreto a 200 Hz** con saturación de $u=\ddot\theta$.
        Mueve los controles para ver cómo cambia la respuesta. Convenciones en `../modelado/README.md`.
        """
    )
    return


@app.cell
def _(mo, np, p):
    inicio = mo.ui.radio(options=["Desde abajo (swing-up)", "Cerca de la vertical"],
                         value="Desde abajo (swing-up)", label="Condición inicial")
    alfa0 = mo.ui.slider(1, 18, value=3, step=1, label="α₀ (solo cerca de la vertical) [°]")
    t_final = mo.ui.slider(2, 30, value=12, step=1, label="duración [s]")
    sw_u = mo.ui.slider(30, 120, value=int(p.SW_U), step=5, label="Swing-up: empuje U [rad/s²]")
    sw_kth = mo.ui.slider(20, 300, value=int(p.SW_KTH), step=10, label="Swing-up: centrado del brazo KTH")
    u_max = mo.ui.slider(10, 300, value=int(p.U_MAX), step=5, label="u máx [rad/s²]")
    kp = mo.ui.slider(100, 800, value=int(p.PID_KP), step=10, label="PID Kp")
    ki = mo.ui.slider(0, 400, value=int(p.PID_KI), step=10, label="PID Ki")
    kd = mo.ui.slider(5, 80, value=int(p.PID_KD), step=1, label="PID Kd")
    q_theta = mo.ui.slider(-2, 3, value=1, step=0.5, label="LQR log10 Q[θ]")
    q_alfa = mo.ui.slider(0, 4, value=np.log10(p.LQR_Q[2, 2]), step=0.5, label="LQR log10 Q[α]")
    r_u = mo.ui.slider(-3, 1, value=np.log10(p.LQR_R[0, 0]), step=0.5, label="LQR log10 R")
    mo.hstack(
        [
            mo.vstack([inicio, alfa0, t_final, u_max]),
            mo.vstack([sw_u, sw_kth]),
            mo.vstack([kp, ki, kd]),
            mo.vstack([q_theta, q_alfa, r_u]),
        ],
        justify="start",
        gap=3,
    )
    return alfa0, inicio, kd, ki, kp, q_alfa, q_theta, r_u, sw_kth, sw_u, t_final, u_max


@app.cell
def _(LQR, PID, SwingUp, alfa0, inicio, kd, ki, kp, np, p, q_alfa, q_theta, r_u, simular, sw_kth, sw_u, t_final, u_max):
    p.SW_U, p.SW_KTH = float(sw_u.value), float(sw_kth.value)    # parámetros del swing-up
    _abajo = inicio.value.startswith("Desde abajo")
    _x0 = list(p.X0_ABAJO) if _abajo else [0.0, 0.0, np.deg2rad(alfa0.value), 0.0]
    _q = np.diag([10.0**q_theta.value, p.LQR_Q[1, 1], 10.0**q_alfa.value, p.LQR_Q[3, 3]])
    _r = np.array([[10.0**r_u.value]])
    _env = (lambda c: SwingUp(c)) if _abajo else (lambda c: c)
    res_pid = simular(_env(PID(kp.value, ki.value, kd.value)), x0=_x0, t_final=t_final.value, u_max=u_max.value)
    res_lqr = simular(_env(LQR(_q, _r)), x0=_x0, t_final=t_final.value, u_max=u_max.value)
    return res_lqr, res_pid


@app.cell
def _(go, make_subplots, mo, np, p, res_lqr, res_pid, u_max):
    def _alfa_grados(res):
        _a = np.unwrap(res["x"][:, 2])
        return np.degrees(_a - 2 * np.pi * np.round(_a[-1] / (2 * np.pi)))

    _fig = make_subplots(rows=3, cols=1, shared_xaxes=True, vertical_spacing=0.06,
                         subplot_titles=("α [°]", "θ [°]", "u = θ̈ [rad/s²]"))
    for _res, _nombre, _color in [(res_pid, "PID", "#ff7f0e"), (res_lqr, "LQR", "#1f77b4")]:
        _t = _res["t"]
        _fig.add_trace(go.Scatter(x=_t, y=_alfa_grados(_res), name=_nombre,
                                  line=dict(color=_color), legendgroup=_nombre), row=1, col=1)
        _fig.add_trace(go.Scatter(x=_t, y=np.degrees(_res["x"][:, 0]), name=_nombre,
                                  line=dict(color=_color), legendgroup=_nombre, showlegend=False), row=2, col=1)
        _fig.add_trace(go.Scatter(x=_t, y=_res["u"], name=_nombre, line=dict(color=_color, shape="hv"),
                                  legendgroup=_nombre, showlegend=False), row=3, col=1)
    for _res in (res_pid, res_lqr):
        if _res["t_captura"] is not None:
            _fig.add_vline(x=_res["t_captura"], line=dict(color="gray", dash="dash", width=1))
    _fig.add_hline(y=180, line=dict(color="gray", dash="dot"), row=2, col=1)
    _fig.add_hline(y=-180, line=dict(color="gray", dash="dot"), row=2, col=1)
    _fig.update_xaxes(title_text="tiempo [s]", row=3, col=1)
    _fig.update_layout(height=700, margin=dict(t=40, b=40), hovermode="x unified")

    _etiq = {"ok": "✅ estable", "caida": "❌ cayó (|α| > 20°)", "limite_brazo": "❌ brazo en ±180°",
             "sin_captura": "❌ no logró levantarlo"}
    mo.vstack([
        mo.md(f"**PID:** {_etiq[res_pid['estado']]} &nbsp;|&nbsp; **LQR:** {_etiq[res_lqr['estado']]}"
              f" &nbsp;|&nbsp; u saturada a ±{u_max.value} rad/s²"
              + (f" &nbsp;|&nbsp; captura (línea punteada) a los {res_lqr['t_captura']:.2f} s"
                 if res_lqr["t_captura"] is not None else "")),
        mo.ui.plotly(_fig),
    ])
    return


@app.cell
def _(ganancia_lqr, mo, np, p, q_alfa, q_theta, r_u):
    _q = np.diag([10.0**q_theta.value, p.LQR_Q[1, 1], 10.0**q_alfa.value, p.LQR_Q[3, 3]])
    _K = ganancia_lqr(_q, np.array([[10.0**r_u.value]]))[0]
    mo.md(
        f"""
        **Ganancia LQR** (u = −K·x, x = [θ, θ̇, α, α̇]):
        `K = [{_K[0]:.2f}, {_K[1]:.2f}, {_K[2]:.2f}, {_K[3]:.2f}]`
        """
    )
    return


if __name__ == "__main__":
    app.run()
