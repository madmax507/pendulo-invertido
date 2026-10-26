"""Parámetros del péndulo invertido rotatorio (todo en un solo lugar).

Convenciones (ver ../modelado/README.md):
  θ  = ángulo del brazo [rad], positivo antihorario visto desde arriba.
  α  = ángulo del péndulo desde la vertical hacia arriba [rad]; positivo hacia +θ (tangencial).
  u  = θ̈, aceleración angular del brazo [rad/s²] (entrada de control).
"""
import numpy as np

# ---------------- Físicos ----------------
L = 0.30      # longitud de la varilla [m]
r = 0.10      # longitud del brazo [m]
m = 0.05      # masa de la varilla [kg]
g = 9.81      # gravedad [m/s²]
b = 0.001     # fricción viscosa del pivote [N·m·s/rad]

# ---------------- Derivados (varilla uniforme) ----------------
l = L / 2                 # distancia pivote → centro de masa [m]
J0 = m * L**2 / 3         # inercia respecto al pivote [kg·m²]
a = 3 * g / (2 * L)       # coeficiente del modelo lineal [1/s²]
k = 3 * r / (2 * L)       # ganancia de la entrada [adimensional]
c = b / J0                # amortiguamiento [1/s]

# ---------------- Motor y sensores ----------------
PASOS_POR_VUELTA = 3200       # Nema 17 (200 pasos) × microstepping 1/16
CUENTAS_POR_VUELTA = 4000     # encoder 1000 PPR × 4 (cuadratura)
U_MAX = 120.0                 # aceleración máxima del brazo [rad/s²] (supuesto, validar con el motor)
W_MAX = 15.0                  # velocidad máxima del brazo [rad/s] (≈ 7.6 kHz de pasos)

# ---------------- Control discreto y seguridad ----------------
FS = 200.0                    # frecuencia del lazo de control [Hz]
TS = 1.0 / FS                 # periodo de muestreo [s]
ALFA_SEGURIDAD = np.deg2rad(20.0)    # motor apagado si |α| supera este valor
THETA_LIMITE = np.pi                 # límite del brazo ±180°

# ---------------- Escenario de simulación ----------------
T_FINAL = 6.0                       # duración [s]
X0 = np.array([0.0, 0.0, np.deg2rad(3.0), 0.0])   # [θ, θ̇, α, α̇] inicial: 3° de inclinación

# ---------------- Ganancias ----------------
# PID sobre α:  u = Kp·α + Ki·∫α + Kd·α̇   (signo + : si el péndulo cae hacia +α, el brazo acelera hacia +θ)
PID_KP = 300.0
PID_KI = 100.0
PID_KD = 28.0
PID_N = 20.0                        # filtro de la derivada [rad/s] (polo en N)

# LQR con x = [θ, θ̇, α, α̇]:  u = -K·x
LQR_Q = np.diag([10.0, 1.0, 200.0, 1.0])
LQR_R = np.array([[0.05]])

# ---------------- Swing-up (levantar el péndulo desde abajo) ----------------
# Control por energía: u = -U_SW·sat(KE·(E0 - E))·signo(α̇·cosα) - KTH·θ - KW·θ̇
# La energía se normaliza con m·g·l: vale 0 arriba (en reposo) y -2 colgando en reposo.
X0_ABAJO = np.array([0.0, 0.0, np.pi, 0.0])   # péndulo colgando (α = π) y brazo en home (θ = 0)
T_FINAL_SWINGUP = 15.0                         # duración de la simulación con swing-up [s]
SW_U = 60.0                   # aceleración máxima del swing-up [rad/s²]
SW_E_OBJ = 0.0                # energía objetivo normalizada (0 = justo la del equilibrio arriba)
SW_KE = 4.0                   # ganancia sobre el error de energía normalizado
SW_KTH = 80.0                # mantiene el brazo cerca de θ = 0 durante el swing-up [1/s²]
SW_KW = 2.0                   # amortigua la velocidad del brazo durante el swing-up [1/s]
# Captura: se pasa a balanceo cuando V(x) = xᵀ·P·x < SW_V_CAPTURA (P = solución de Riccati del LQR)
# y |α| < SW_ALFA_CAPTURA. Con V < 12800 el LQR atrapó el 100 % de 200 estados aleatorios probados
# (modelo no lineal, con saturación); se usa 8000 por margen.
SW_V_CAPTURA = 8000.0
SW_ALFA_CAPTURA = np.deg2rad(20.0)
