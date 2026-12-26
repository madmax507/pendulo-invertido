"""
Control PID del péndulo invertido (kit STEVAL-EDUKIT01) usando control_comms.py
del repo ShawnHymel/pendulum-pid. Copia este archivo junto a control_comms.py.
"""
import time
from control_comms import ControlComms, StatusCode, DebugLevel

# --- Conexión ---------------------------------------------------------------
SERIAL_PORT = "COM10"   # Linux: "/dev/ttyACM0"   Mac: "/dev/tty.usbmodemXXXX"
BAUD_RATE = 500_000      # DEBE ser igual a BAUD_RATE en pendulum-controller.ino

# --- Comandos que entiende el sketch de Arduino -----------------------------
CMD_SET_HOME, CMD_MOVE_TO, CMD_MOVE_BY, CMD_SET_STEP_MODE = 0, 1, 2, 3
STEP_MODE_8 = 3

# --- PID (el tiempo va en milisegundos, igual que en el notebook original) --
K_P = 0.9
K_I = 0
K_D=0
DIRECTION = 1            # pon -1 si el brazo empuja el péndulo HACIA donde cae
SETPOINT = 180.3      # 0° = colgando (al reiniciar la placa), 180° = arriba
GUARD = (160.0, 220.0)   # si sale de este rango, se da por caído y se para
MAX_MOVE = 30.0          # máximo de grados que se mueve el motor por paso


def main():
    ctrl = ControlComms(timeout=1.0, debug_level=DebugLevel.DEBUG_ERROR)
    if ctrl.connect(SERIAL_PORT, BAUD_RATE) is not StatusCode.OK:
        raise SystemExit("No se pudo abrir el puerto serie")

    # El ESP32 puede reiniciarse al abrir el puerto: esperar a que arranque
    # y descartar los mensajes de arranque.
    time.sleep(2)
    ctrl.ser.reset_input_buffer()

    ctrl.step(CMD_SET_STEP_MODE, [STEP_MODE_8])
    if not ctrl.step(CMD_SET_HOME, [0]):
        raise SystemExit("La placa no responde (¿baud rate o puerto incorrecto?)")

    input("Sostén el péndulo vertical hacia ARRIBA y pulsa Enter para soltarlo...")

    resp = ctrl.step(CMD_MOVE_BY, [0])
    if not resp:
        raise SystemExit("La placa no responde")
    _, t_prev, _, obs = resp
    error_prev = SETPOINT - obs[0]
    integral = 0.0
    move = 0.0
    steps = 0

    try:
        while True:
            resp = ctrl.step(CMD_MOVE_BY, [move])
            if not resp:
                continue
            _, t, _, obs = resp
            enc_deg = obs[0]

            if not GUARD[0] <= enc_deg <= GUARD[1]:
                print(f"El péndulo cayó ({enc_deg:.1f}°) tras {steps} pasos")
                break

            dt = t - t_prev              # ms, medido por el micro
            t_prev = t
            if dt <= 0:                  # evita dividir entre cero
                continue

            error = SETPOINT - enc_deg
            new_integral = integral + error * dt
            derivative = (error - error_prev) / dt
            error_prev = error

            out = DIRECTION * (K_P * error + K_I * new_integral + K_D * derivative)
            move = max(-MAX_MOVE, min(MAX_MOVE, out))
            if move == out:              # anti-windup: no integrar si está saturado
                integral = new_integral
            steps += 1
    except KeyboardInterrupt:
        print("Detenido con Ctrl+C")
    finally:
        ctrl.step(CMD_MOVE_BY, [0])
        ctrl.close()


if __name__ == "__main__":
    main()
