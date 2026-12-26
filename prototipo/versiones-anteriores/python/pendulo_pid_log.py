"""Igual que pendulo_pid.py pero graba cada paso y lo imprime al terminar.
Sirve para ver qué ordena el PID y cómo responde el motor."""
import time
import pendulo_pid as P
from control_comms import ControlComms, StatusCode, DebugLevel


def main():
    ctrl = ControlComms(timeout=1.0, debug_level=DebugLevel.DEBUG_ERROR)
    if ctrl.connect(P.SERIAL_PORT, P.BAUD_RATE) is not StatusCode.OK:
        raise SystemExit("No se pudo abrir el puerto serie")
    time.sleep(2)
    ctrl.ser.reset_input_buffer()
    ctrl.step(P.CMD_SET_HOME, [0])

    input("Sostén el péndulo vertical hacia ARRIBA y pulsa Enter para soltarlo...")

    resp = ctrl.step(P.CMD_MOVE_BY, [0])
    _, t_prev, _, obs = resp
    error_prev = P.SETPOINT - obs[0]
    integral, move = 0.0, 0.0
    log = []          # (ms, ángulo péndulo, ángulo motor, orden enviada)
    t0 = t_prev

    try:
        while True:
            resp = ctrl.step(P.CMD_MOVE_BY, [move])
            if not resp:
                continue
            _, t, _, obs = resp
            enc_deg, mot_deg = obs[0], obs[1]
            log.append((t - t0, enc_deg, mot_deg, move))
            if not P.GUARD[0] <= enc_deg <= P.GUARD[1]:
                break
            dt = t - t_prev
            t_prev = t
            if dt <= 0:
                continue
            error = P.SETPOINT - enc_deg
            new_integral = integral + error * dt
            derivative = (error - error_prev) / dt
            error_prev = error
            out = P.DIRECTION * (P.K_P * error + P.K_I * new_integral + P.K_D * derivative)
            move = max(-P.MAX_MOVE, min(P.MAX_MOVE, out))
            if move == out:
                integral = new_integral
    except KeyboardInterrupt:
        pass
    finally:
        ctrl.step(P.CMD_MOVE_BY, [0])
        ctrl.close()

    titulo = (f"K_P={P.K_P}  K_I={P.K_I}  K_D={P.K_D}  "
              f"DIRECTION={P.DIRECTION}  SETPOINT={P.SETPOINT}  "
              f"(duró {log[-1][0]} ms, {len(log)} pasos)")
    print("\n" + titulo)
    graficar(log, titulo)


def graficar(log, titulo):
    import matplotlib.pyplot as plt
    ms = list(range(len(log)))          # eje X = número de paso del control
    pend = [r[1] for r in log]
    # el ángulo del motor da la vuelta en 360°: lo "desenvuelvo" para ver el movimiento real
    mot, previo, offset = [], None, 0.0
    for r in log:
        a = r[2]
        if previo is not None:
            if a - previo > 180: offset -= 360
            elif a - previo < -180: offset += 360
        previo = a
        mot.append(a + offset)
    orden = [r[3] for r in log]

    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(9, 8))
    ax[0].plot(ms, pend, color="tab:blue")
    ax[0].axhline(P.SETPOINT, color="gray", ls="--", label="setpoint")
    ax[0].axhline(P.GUARD[0], color="red", ls=":", label="límite de caída")
    ax[0].axhline(P.GUARD[1], color="red", ls=":")
    ax[0].set_ylabel("Péndulo (°)"); ax[0].legend(loc="best")
    ax[1].plot(ms, mot, color="tab:orange")
    ax[1].set_ylabel("Motor (°)")
    ax[2].plot(ms, orden, color="tab:green")
    ax[2].axhline(0, color="gray", lw=0.5)
    ax[2].set_ylabel("Orden enviada (°/paso)"); ax[2].set_xlabel("Pasos")
    fig.suptitle(titulo, fontsize=10)
    fig.tight_layout()
    archivo = "ultima_corrida.png"
    fig.savefig(archivo, dpi=120)
    print(f"Gráfica guardada en {archivo}")
    plt.show()


if __name__ == "__main__":
    main()
