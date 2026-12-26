"""Genera firmware-experimental/include/parametros_sim.h a partir de parametros.py y del LQR.

Así el firmware usa exactamente los mismos parámetros y ganancias que la simulación.
Volver a correr este script cada vez que se cambie algo en parametros.py:

    python exportar_firmware.py
"""
from pathlib import Path

import numpy as np

import parametros as p
from controladores import lqr_discreto

SALIDA = Path(__file__).parent / "firmware-experimental" / "include" / "parametros_sim.h"


def f(valor):
    """Número como literal float de C++ (9 cifras significativas)."""
    texto = f"{float(valor):.9g}"
    if not any(c in texto for c in ".eEn"):      # "200" no es literal float en C++: debe ser "200.0f"
        texto += ".0"
    return texto + "f"


def main():
    K, P = lqr_discreto()
    escalares = [
        ("a", p.a, "coeficiente del modelo lineal 3g/(2L) [1/s²]; la energía normalizada es α̇²/(2a) + cosα - 1"),
        ("FS", p.FS, "frecuencia del lazo de control [Hz]"),
        ("TS", p.TS, "periodo de muestreo [s]"),
        ("U_MAX", p.U_MAX, "aceleración máxima del brazo [rad/s²]"),
        ("W_MAX", p.W_MAX, "velocidad máxima del brazo [rad/s]"),
        ("ALFA_SEGURIDAD", p.ALFA_SEGURIDAD, "motor apagado si |α| lo supera en modo balanceo [rad]"),
        ("THETA_LIMITE", p.THETA_LIMITE, "límite del brazo ±θ [rad]"),
        ("PID_KP", p.PID_KP, ""), ("PID_KI", p.PID_KI, ""), ("PID_KD", p.PID_KD, ""),
        ("PID_N", p.PID_N, "polo del filtro de la derivada [rad/s]"),
        ("SW_U", p.SW_U, "swing-up: empuje máximo [rad/s²]"),
        ("SW_E_OBJ", p.SW_E_OBJ, "swing-up: energía objetivo normalizada"),
        ("SW_KE", p.SW_KE, "swing-up: ganancia del error de energía"),
        ("SW_KTH", p.SW_KTH, "swing-up: centrado del brazo (posición)"),
        ("SW_KW", p.SW_KW, "swing-up: amortiguación del brazo (velocidad)"),
        ("SW_V_CAPTURA", p.SW_V_CAPTURA, "captura: V(x) = xᵀPx menor que este valor"),
        ("SW_ALFA_CAPTURA", p.SW_ALFA_CAPTURA, "captura: |α| menor que este valor [rad]"),
    ]
    lineas = [
        "// ARCHIVO GENERADO por simulacion/exportar_firmware.py — NO editar a mano.",
        "// Fuente de verdad: simulacion/parametros.py. Para actualizarlo: python exportar_firmware.py",
        "#pragma once",
        "",
        "namespace sim {",
        "",
    ]
    for nombre, valor, comentario in escalares:
        lineas.append(f"constexpr float {nombre} = {f(valor)};" + (f"  // {comentario}" if comentario else ""))
    lineas += ["", "// Ganancia del LQR discreto: u = -K·x con x = [θ, θ̇, α, α̇]",
               "constexpr float LQR_K[4] = {" + ", ".join(f(v) for v in K[0]) + "};",
               "", "// P de la ecuación de Riccati: V(x) = xᵀ·P·x define la región de captura del LQR",
               "constexpr float LQR_P[4][4] = {"]
    for fila in P:
        lineas.append("    {" + ", ".join(f(v) for v in fila) + "},")
    lineas += ["};", "", "}  // namespace sim", ""]
    SALIDA.parent.mkdir(parents=True, exist_ok=True)
    SALIDA.write_text("\n".join(lineas), encoding="utf-8")
    print(f"Escrito {SALIDA}")
    print("K =", np.round(K, 3))


if __name__ == "__main__":
    main()
