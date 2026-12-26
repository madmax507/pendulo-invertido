"""Verifica que la lógica de control del firmware (C++) calcula lo mismo que la simulación (Python).

Compila firmware-experimental/src/controlador.cpp junto con firmware-experimental/pruebas/host_controlador.cpp para el PC, lo
alimenta con miles de estados aleatorios y compara swing-up, LQR, V(x), captura, PID y limitación de u.
No necesita el ESP32 ni PlatformIO, solo un compilador de C++ (g++, clang++ o ziglang).

    python verificar_firmware.py
"""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

import parametros as p
from modelo import envolver, limitar_u, simular
from controladores import PID, LQR, SwingUp, lqr_discreto

RAIZ = Path(__file__).parent.parent
FIRMWARE = RAIZ / "simulacion" / "firmware-experimental"
RTOL, ATOL = 2e-4, 2e-3          # el firmware usa float (32 bits), Python usa double


def buscar_compilador():
    for candidato in (["g++"], ["clang++"], ["c++"]):
        if shutil.which(candidato[0]):
            return candidato
    try:                                            # pip install ziglang
        import ziglang  # noqa: F401
        return [sys.executable, "-m", "ziglang", "c++"]
    except ImportError:
        return None


def compilar(destino):
    comp = buscar_compilador()
    if comp is None:
        sys.exit("No hay compilador de C++ (g++, clang++ o 'pip install ziglang').")
    exe = destino / "host_controlador.exe"
    cmd = comp + ["-std=c++17", "-O1", "-Wall", "-Wextra", "-I", str(FIRMWARE / "include"),
                  str(FIRMWARE / "src" / "controlador.cpp"), str(FIRMWARE / "pruebas" / "host_controlador.cpp"),
                  "-o", str(exe)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("Falló la compilación:\n" + r.stderr)
    if r.stderr.strip():
        print("Advertencias del compilador:\n" + r.stderr)
    return exe


def correr(exe, lineas):
    r = subprocess.run([str(exe)], input="\n".join(lineas) + "\n", capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("El arnés de C++ falló: " + r.stderr)
    return [fila.split() for fila in r.stdout.strip().splitlines()]


def comparar(nombre, c, py, fallos):
    c, py = np.asarray(c, float), np.asarray(py, float)
    ok = np.isclose(c, py, rtol=RTOL, atol=ATOL)
    peor = np.max(np.abs(c - py) / (ATOL + RTOL * np.abs(py))) if len(c) else 0
    print(f"  {nombre:<28} {'OK ' if ok.all() else 'FALLA'}  ({len(c)} muestras, desviación máx. = {peor:.2f}× tolerancia)")
    if not ok.all():
        i = int(np.argmax(~ok))
        fallos.append(f"{nombre}: muestra {i}: C++ = {c[i]}, Python = {py[i]}")


def main():
    rng = np.random.default_rng(1)
    _, P = lqr_discreto()
    fallos = []
    with tempfile.TemporaryDirectory() as tmp:
        exe = compilar(Path(tmp))

        # --- Estados aleatorios: swing-up, LQR, V(x) y captura ---
        n = 3000
        estados = np.column_stack([rng.uniform(-3.1, 3.1, n), rng.uniform(-15, 15, n),
                                   rng.uniform(-np.pi, np.pi, n), rng.uniform(-15, 15, n)])
        # La mitad cerca de la vertical, donde la captura puede ser cierta
        estados[: n // 2] = np.column_stack([rng.uniform(-1.5, 1.5, n // 2), rng.uniform(-5, 5, n // 2),
                                             rng.uniform(-0.35, 0.35, n // 2), rng.uniform(-4, 4, n // 2)])
        salida = correr(exe, [f"S {x[0]:.9g} {x[1]:.9g} {x[2]:.9g} {x[3]:.9g}" for x in estados])
        u_sw_c = np.array([float(f[0]) for f in salida])
        u_lqr_c = np.array([float(f[1]) for f in salida])
        v_c = np.array([float(f[2]) for f in salida])
        cap_c = np.array([int(f[3]) for f in salida])

        lqr = LQR()
        u_lqr_py = np.array([lqr.calcular(x) for x in estados])
        v_py = np.einsum("ij,jk,ik->i", estados, P, estados)
        u_sw_py, cap_py = [], []
        for x in estados:
            sw = SwingUp(PID())
            u = sw.calcular(x)
            cap_py.append(1 if sw.modo == "balanceo" else 0)
            u_sw_py.append(u)
        cap_py, u_sw_py = np.array(cap_py), np.array(u_sw_py)

        comparar("LQR u = -K·x", u_lqr_c, u_lqr_py, fallos)
        comparar("V(x) = xᵀ·P·x", v_c, v_py, fallos)
        # La captura es un umbral: se descartan las muestras que caen justo en el borde por redondeo de float
        borde = np.abs(v_py - p.SW_V_CAPTURA) < 1e-2 * p.SW_V_CAPTURA
        borde |= np.abs(np.abs(estados[:, 2]) - p.SW_ALFA_CAPTURA) < 1e-4
        distintos = (cap_c != cap_py) & ~borde
        print(f"  {'captura (swing-up → balanceo)':<28} {'OK ' if not distintos.any() else 'FALLA'}  "
              f"({int(cap_py.sum())} capturados de {n}; {int(borde.sum())} en el borde descartados)")
        if distintos.any():
            fallos.append(f"captura distinta en {int(distintos.sum())} muestras")
        # u del swing-up solo donde no hay captura (si hay captura, Python devuelve el u del balanceador)
        sel = (cap_py == 0) & ~borde
        comparar("swing-up u (energía)", u_sw_c[sel], u_sw_py[sel], fallos)
        print(f"    (fracción de muestras con swing-up saturado: {np.mean(np.abs(u_sw_py[sel]) > p.SW_U):.0%})")

        # --- PID: la misma secuencia de α que sale de una simulación ---
        res = simular(LQR(), x0=[0, 0, np.deg2rad(8), 0], t_final=1.5)
        alfas = res["x"][:, 2]
        orden = ["R"] + [f"P {a:.9g}" for a in alfas]
        u_pid_c = [float(f[0]) for f in correr(exe, orden)]
        pid = PID()
        pid.reiniciar()
        u_pid_py = [pid.calcular(np.array([0, 0, a, 0])) for a in alfas]
        comparar("PID (secuencia de α)", u_pid_c, u_pid_py, fallos)

        # --- Limitación de u ---
        us = rng.uniform(-400, 400, 1000)
        ws = rng.uniform(-18, 18, 1000)
        u_lim_c = [float(f[0]) for f in correr(exe, [f"L {u:.9g} {w:.9g}" for u, w in zip(us, ws)])]
        comparar("limitar_u (U_MAX y W_MAX)", u_lim_c, [limitar_u(u, w) for u, w in zip(us, ws)], fallos)

        # --- Envolver ángulo a (-π, π] (se compara en el círculo para ignorar ±π equivalentes) ---
        angulos = rng.uniform(-30, 30, 1000)
        env_c = np.array([float(f[0]) for f in correr(exe, [f"E {a:.9g}" for a in angulos])])
        env_py = np.array([envolver(a) for a in angulos])
        comparar("envolver(α) en (-π, π]", np.sin(env_c), np.sin(env_py), fallos)
        comparar("envolver(α) (cos)", np.cos(env_c), np.cos(env_py), fallos)
    if fallos:
        print("\nVERIFICACIÓN FALLIDA:\n  - " + "\n  - ".join(fallos))
        sys.exit(1)
    print("\nVERIFICACIÓN OK: el controlador del firmware coincide con la simulación.")


if __name__ == "__main__":
    main()
