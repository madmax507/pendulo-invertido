"""Lee el ángulo del péndulo 10 s SIN mover el motor.
Úsalo para ver a qué ángulo queda el péndulo cuando lo sostienes vertical."""
import time
from control_comms import ControlComms, StatusCode

PORT, BAUD = "COM10", 500_000

ctrl = ControlComms(timeout=1.0)
if ctrl.connect(PORT, BAUD) is not StatusCode.OK:
    raise SystemExit("No se pudo abrir el puerto")
time.sleep(2)                    # el ESP32 se reinicia al abrir el puerto
ctrl.ser.reset_input_buffer()

print("Sostén el péndulo vertical ARRIBA y quieto. Leyendo 10 segundos...")
fin = time.time() + 10
while time.time() < fin:
    resp = ctrl.step(2, [0])     # mover 0 grados = solo leer
    if resp:
        print(f"péndulo: {resp[3][0]:7.2f}°")
    time.sleep(0.25)
ctrl.close()
