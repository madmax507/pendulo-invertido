import marimo

__generated_with = "0.25.2"
app = marimo.App(width="medium")

with app.setup:
    import time
    import marimo as mo
    import matplotlib.pyplot as plt
    from control_comms import ControlComms, StatusCode, DebugLevel

    # Comandos que entiende el sketch del ESP32
    CMD_SET_HOME, CMD_MOVE_TO, CMD_MOVE_BY, CMD_SET_STEP_MODE = 0, 1, 2, 3
    STEP_MODE_16 = 4

    SETPOINT = 180.0          # 0° = colgando (al reiniciar el ESP32), 180° = arriba
    GUARD = (160.0, 200.0)    # fuera de este rango se da por caído
    MAX_MOVE = 30.0           # grados máximos que se mueve el motor por paso


@app.function
def balancear(ctrl, k_p, k_i, k_d, direction=1, max_seconds=30.0):
    """Bucle PID. El tiempo va en milisegundos, como en el código original.
    Devuelve un diccionario con los datos para graficar."""
    datos = {"t": [], "angulo": [], "motor": [], "salida": [], "motivo": ""}

    resp = ctrl.step(CMD_MOVE_BY, [0])
    if not resp:
        datos["motivo"] = "La placa no responde"
        return datos
    _, t_prev, _, obs = resp
    t0 = t_prev
    error_prev = SETPOINT - obs[0]
    integral = 0.0
    move = 0.0

    try:
        while True:
            resp = ctrl.step(CMD_MOVE_BY, [move])
            if not resp:
                continue
            _, t, _, obs = resp
            enc_deg, stp_deg = obs[0], obs[1]

            if not GUARD[0] <= enc_deg <= GUARD[1]:
                datos["motivo"] = f"El péndulo cayó ({enc_deg:.1f}°)"
                break
            if (t - t0) / 1000.0 > max_seconds:
                datos["motivo"] = f"Tiempo máximo alcanzado ({max_seconds:g} s)"
                break

            dt = t - t_prev
            t_prev = t
            if dt <= 0:
                continue

            error = SETPOINT - enc_deg
            new_integral = integral + error * dt
            derivative = (error - error_prev) / dt
            error_prev = error

            out = direction * (k_p * error + k_i * new_integral + k_d * derivative)
            move = max(-MAX_MOVE, min(MAX_MOVE, out))
            if move == out:        # anti-windup
                integral = new_integral

            datos["t"].append((t - t0) / 1000.0)
            datos["angulo"].append(enc_deg)
            datos["motor"].append(stp_deg)
            datos["salida"].append(move)
    except KeyboardInterrupt:
        datos["motivo"] = "Detenido por el usuario"
    finally:
        ctrl.step(CMD_MOVE_BY, [0])

    return datos


@app.cell
def _():
    mo.md("""
    # Péndulo invertido con ESP32 — PID

    1. Deja el péndulo **colgando quieto**, escribe el puerto y pulsa **Conectar**.
    2. Ajusta las ganancias.
    3. Sostén el péndulo **arriba** y pulsa **Iniciar**.
    """)
    return


@app.cell
def _():
    puerto = mo.ui.text(value="COM10", label="Puerto")
    baudios = mo.ui.number(value=500000, label="Baudios")
    boton_conectar = mo.ui.run_button(label="Conectar")
    mo.hstack([puerto, baudios, boton_conectar], justify="start")
    return baudios, boton_conectar, puerto


@app.cell
def _(baudios, boton_conectar, puerto):
    mo.stop(not boton_conectar.value, mo.md("*Sin conectar.*"))

    ctrl = ControlComms(timeout=1.0, debug_level=DebugLevel.DEBUG_ERROR)
    if ctrl.connect(puerto.value, int(baudios.value)) is not StatusCode.OK:
        mo.stop(True, mo.md(f"**No se pudo abrir {puerto.value}.** "
                            "¿Está cerrado el Monitor Serie del Arduino IDE?"))

    time.sleep(2)                    # el ESP32 puede reiniciarse al abrir el puerto
    ctrl.ser.reset_input_buffer()
    ctrl.step(CMD_SET_STEP_MODE, [STEP_MODE_16])
    _resp = ctrl.step(CMD_SET_HOME, [0])
    mo.stop(not _resp, mo.md("**La placa no responde.** Revisa puerto y baudios."))

    mo.md(f"✅ Conectado a **{puerto.value}**. Ángulo actual: **{_resp[3][0]:.1f}°** "
          "(debería ser cerca de 0° con el péndulo colgando).")
    return (ctrl,)


@app.cell
def _():
    k_p = mo.ui.number(start=0, stop=100, step=0.01, value=1.0, label="K_P")
    k_i = mo.ui.number(start=0, stop=10, step=0.001, value=0.005, label="K_I")
    k_d = mo.ui.number(start=0, stop=100, step=0.01, value=0.0, label="K_D")
    direccion = mo.ui.dropdown({"+1": 1, "-1": -1}, value="+1", label="Dirección")
    duracion = mo.ui.number(start=1, stop=600, value=30, label="Duración máx. (s)")
    boton_iniciar = mo.ui.run_button(label="Iniciar")
    mo.vstack([
        mo.hstack([k_p, k_i, k_d], justify="start"),
        mo.hstack([direccion, duracion, boton_iniciar], justify="start"),
        mo.md("*Si el brazo empuja el péndulo hacia el lado en que cae, cambia la "
              "dirección a -1. Para parar antes de tiempo, usa el botón de "
              "interrumpir de marimo.*"),
    ])
    return boton_iniciar, direccion, duracion, k_d, k_i, k_p


@app.cell
def _(boton_iniciar, ctrl, direccion, duracion, k_d, k_i, k_p):
    mo.stop(not boton_iniciar.value, mo.md("*Pulsa **Iniciar** con el péndulo arriba.*"))
    datos = balancear(ctrl, k_p.value, k_i.value, k_d.value,
                      direccion.value, duracion.value)
    _dur = datos["t"][-1] if datos["t"] else 0.0
    mo.md(f"**{datos['motivo']}** — se mantuvo **{_dur:.2f} s** "
          f"({len(datos['t'])} pasos).")
    return (datos,)


@app.cell
def _(datos):
    mo.stop(not datos["t"])
    _fig, _ax = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
    _ax[0].axhline(SETPOINT, color="red", linewidth=1)
    _ax[0].plot(datos["t"], datos["angulo"])
    _ax[0].set_ylabel("Péndulo (°)")
    _ax[1].plot(datos["t"], datos["motor"])
    _ax[1].set_ylabel("Motor (°)")
    _ax[2].plot(datos["t"], datos["salida"])
    _ax[2].set_ylabel("Salida PID (°)")
    _ax[2].set_xlabel("Tiempo (s)")
    _fig.tight_layout()
    _fig
    return


if __name__ == "__main__":
    app.run()
