"""Graba una prueba del firmware furuta_pid.ino y dibuja la gráfica al terminar
(grados vs pasos). NO es en vivo: la ventana aparece cuando termina la prueba.

Uso:
    python grabar_furuta.py

1. Cierra el Monitor Serie de Arduino IDE (solo un programa puede usar el puerto).
2. Ejecuta el script. El ESP32 se reinicia, se arma solo a los 5 s.
3. Levanta el péndulo cerca de la vertical y suéltalo.
4. Termina solo ~1 s después de que se caiga, o con Ctrl+C.

Guarda corrida_furuta.png y corrida_furuta.csv en esta carpeta.
"""
import csv
import time

import serial

PORT = "COM10"
BAUD = 921_600
CAIDA_DEG = 35.0         # igual que CAIDA_DEG del firmware (línea roja en la gráfica)
ESPERA_ARRANQUE_S = 3.0  # tiempo para que el ESP32 termine de reiniciarse


def abrir():
    s = serial.Serial(dsrdtr=False)
    s.port, s.baudrate, s.timeout = PORT, BAUD, 0.2
    s.dtr = False
    s.rts = False
    s.open()
    return s


def leer_lineas(s, segundos):
    """Lee todo lo que llegue durante `segundos` y devuelve las líneas de texto."""
    fin = time.time() + segundos
    buf = b""
    while time.time() < fin:
        buf += s.read(4096)
    return buf.decode("utf-8", "replace").splitlines()


def es_dato(linea):
    p = linea.strip().split(",")
    if len(p) != 4:
        return None
    try:
        return [float(x) for x in p]
    except ValueError:
        return None


def main():
    s = abrir()
    print("Esperando a que el ESP32 arranque...")
    leer_lineas(s, ESPERA_ARRANQUE_S)         # descarta el mensaje de arranque

    # Activar la telemetría ('t' alterna: si ya estaba activa, la apagaría)
    s.write(b"t\n")
    prueba = leer_lineas(s, 1.0)
    if not any(es_dato(l) for l in prueba):
        s.write(b"t\n")                        # estaba activa y la apagamos: reactivar
        prueba = leer_lineas(s, 1.0)
    if not any(es_dato(l) for l in prueba):
        s.close()
        raise SystemExit("No llegan datos. ¿Está subido furuta_pid.ino? ¿Monitor Serie cerrado?")

    print("Grabando. Levanta el péndulo y suéltalo. Ctrl+C para terminar.")
    filas = []        # (paso, ms, péndulo°, brazo°, velocidad°/s)
    eventos = []      # (paso, texto)
    t_caida = None
    buf = b""
    try:
        while True:
            buf += s.read(4096)
            while b"\n" in buf:
                linea, buf = buf.split(b"\n", 1)
                txt = linea.decode("utf-8", "replace").strip()
                d = es_dato(txt)
                if d:
                    filas.append((len(filas), *d))
                elif txt and not txt.startswith("ms,"):
                    eventos.append((len(filas), txt))
                    print(f"  [paso {len(filas)}] {txt}")
                    if txt.startswith("CAIDO") and any(e[1].startswith("CAPTURADO") for e in eventos):
                        t_caida = time.time()
            if t_caida and time.time() - t_caida > 1.0:
                break
    except KeyboardInterrupt:
        print("\nDetenido con Ctrl+C")
    finally:
        s.write(b"t\n")                        # apagar la telemetría
        s.close()

    if not filas:
        raise SystemExit("No se grabó nada.")
    guardar(filas)
    graficar(filas, eventos)


def guardar(filas):
    with open("corrida_furuta.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["paso", "ms", "pendulo_deg", "brazo_deg", "vel_deg_s"])
        w.writerows(filas)
    print("Datos guardados en corrida_furuta.csv")


def graficar(filas, eventos):
    import matplotlib.pyplot as plt
    pasos = [r[0] for r in filas]
    pend = [r[2] for r in filas]
    brazo = [r[3] for r in filas]
    vel = [r[4] for r in filas]
    dur_ms = filas[-1][1] - filas[0][1]

    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(9, 8))
    ax[0].plot(pasos, pend, color="tab:blue")
    ax[0].axhline(0, color="gray", ls="--", label="vertical (0°)")
    ax[0].axhline(CAIDA_DEG, color="red", ls=":", label="límite de caída")
    ax[0].axhline(-CAIDA_DEG, color="red", ls=":")
    ax[0].set_ylabel("Péndulo (°)")
    ax[0].legend(loc="best")
    ax[1].plot(pasos, brazo, color="tab:orange")
    ax[1].set_ylabel("Brazo (°)")
    ax[2].plot(pasos, vel, color="tab:green")
    ax[2].axhline(0, color="gray", lw=0.5)
    ax[2].set_ylabel("Velocidad brazo (°/s)")
    ax[2].set_xlabel("Pasos (1 paso = 1 muestra, cada 20 ms)")
    for paso, txt in eventos:                  # marcas de captura / caída
        for a in ax:
            a.axvline(paso, color="purple", lw=0.8, alpha=0.6)
        ax[0].annotate(txt.split(":")[0], (paso, ax[0].get_ylim()[1]),
                       rotation=90, va="top", ha="right", fontsize=7, color="purple")
    fig.suptitle(f"Prueba furuta_pid  ({len(filas)} pasos, {dur_ms:.0f} ms)", fontsize=10)
    fig.tight_layout()
    fig.savefig("corrida_furuta.png", dpi=120)
    print("Gráfica guardada en corrida_furuta.png")
    plt.show()


if __name__ == "__main__":
    main()
