# Simulación

> Estudio previo a la construcción. La versión final del péndulo usa MATLAB y está en
> [`prototipo/sintonia-matlab/`](../prototipo/sintonia-matlab/README.md).

Simulación en Python del péndulo invertido rotatorio con el **modelo no lineal** (ver
[`../modelado/README.md`](../modelado/README.md)), **control discreto a 200 Hz** y **saturación** de la
aceleración $u=\ddot\theta$. Compara tres casos:

1. **Sin control:** el péndulo cae (polo inestable en $+6.68\ \text{s}^{-1}$).
2. **PID sobre α.**
3. **LQR de 4 estados** $[\theta,\dot\theta,\alpha,\dot\alpha]$.

## Archivos

| Archivo | Contenido |
|---|---|
| `parametros.py` | **Todos** los parámetros: físicos, motor, saturación, seguridad, ganancias |
| `modelo.py` | Modelo no lineal, matrices lineales $A,B$ y lazo de simulación discreto (`solve_ivp`) |
| `controladores.py` | `SinControl`, `PID` (derivada filtrada, anti-windup), `LQR` (discreto, python-control) y `SwingUp` (levanta el péndulo y entrega a PID/LQR) |
| `simular.py` | Corre los casos A y B, guarda PNG y GIF en `resultados/` y **verifica** que el LQR estabiliza y que el swing-up funciona |
| `animacion.py` | Animación matplotlib (vista superior + lateral) exportada como GIF |
| `app_marimo.py` | Interfaz web interactiva (marimo + plotly): elegir inicio (abajo / arriba) y mover ganancias |
| `exportar_firmware.py` | Genera `firmware-experimental/include/parametros_sim.h` (ganancias, K y P del LQR, parámetros del swing-up) |
| `verificar_firmware.py` | Compila la lógica de control del firmware para el PC y la compara con Python (necesita `g++`/`clang++` o `pip install ziglang`) |
| `resultados/` | Gráficas y GIFs generados |

## Instalación y uso en Windows (PowerShell)

Requiere Python 3.10 o superior.

```powershell
cd simulacion
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

> Si PowerShell bloquea el script de activación:
> `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, o usa `.\.venv\Scripts\python.exe` directamente.
>
> Mantén el proyecto en una ruta **corta** (por ejemplo `C:\proyectos\pendulo-invertido`): con rutas muy
> largas Windows puede fallar al cargar DLL de Pillow/matplotlib.

Correr la simulación (genera PNG y GIF en `resultados/`, tarda unos segundos):

```powershell
python simular.py
python simular.py --sin-gif     # solo gráficas y verificación (más rápido)
```

Abrir la interfaz interactiva:

```powershell
marimo edit app_marimo.py       # editor con el código
marimo run app_marimo.py        # solo la interfaz, sin código
```

## Resultados (parámetros de prueba)

### A) Balanceo cerca de la vertical (α₀ = 3°)

| Caso | Resultado |
|---|---|
| Sin control | Cae: llega a 180° en ≈ 0.75 s |
| PID sobre α | Estabiliza α, **pero el brazo deriva** y llega al límite de ±180° a los ≈ 24 s |
| LQR 4 estados | Estabiliza α y devuelve el brazo a θ ≈ 0 |

![Comparación PID vs LQR](resultados/comparacion_pid_lqr.png)

**Por qué el PID deriva:** solo mide α. Al regresar el péndulo a la vertical, el brazo conserva una velocidad
residual $\dot	heta 
eq 0$ que el PID no ve ni corrige. El LQR realimenta $	heta$ y $\dot	heta$, por eso el
brazo se detiene y vuelve a su origen.

### B) Desde abajo (α₀ = 180°)

| Caso | Resultado |
|---|---|
| Swing-up + LQR | Captura a los ≈ 1.9 s; luego estabiliza con el brazo en θ ≈ 0 (brazo máx. ≈ 94°) |
| Swing-up + PID | Captura a los ≈ 1.9 s, pero después el brazo deriva hasta el límite de ±180° |

![Swing-up desde abajo](resultados/swingup_pid_lqr.png)

![Animación swing-up + LQR](resultados/animacion_swingup_lqr.gif)

**Cómo funciona el swing-up** (`SwingUp` en `controladores.py`):

$$
u = -U_{sw}\,\mathrm{sat}ig(K_E\,(E_0 - E)ig)\,\mathrm{sign}(\dotlpha\coslpha) \;-\; K_	heta\,	heta - K_\omega\,\dot	heta
$$

con $E = \dfrac{J_0\dotlpha^2}{2mgl} + \coslpha - 1$ la energía normalizada del péndulo ($-2$ colgando, $0$ arriba en
reposo). El primer término bombea energía cuando falta y la **frena cuando sobra** (la saturación es simétrica); los
otros dos mantienen el brazo cerca del centro. En la simulación el péndulo pasa de largo una vez por arriba, se
frena y queda dentro de la zona de captura.

**Cuándo pasa a balanceo:** cuando $V(x) = x^T P x < 8000$ y $|lpha| < 20°$, con $P$ la solución de la ecuación de
Riccati del LQR. Ese umbral sale de una prueba numérica: con $V < 12800$ el LQR atrapó el 100 % de 200 estados
aleatorios (modelo no lineal, con saturación). Un criterio más permisivo (por ejemplo, solo $|lpha| < 15°$)
hacía que a veces el LQR no pudiera atrapar el péndulo.

**Robustez comprobada:** el swing-up + LQR funciona con $lpha_0 = 180° \pm 6°$, con $u$ limitada a 80 rad/s², y con
la longitud de la varilla y el brazo cambiados ±10 % respecto al modelo. Con $u$ limitada a 60 rad/s² también
captura, pero el brazo llega a ≈ 153° (cerca del límite de ±180°).

## Supuestos y limitaciones

- **`U_MAX = 120 rad/s²` y `W_MAX = 15 rad/s` son supuestos**, no medidos: deben validarse con el motor real
  (el torque disponible de un Nema 17 con A4988 a 12 V cae al subir la velocidad). Se pueden cambiar en
  `parametros.py` o con el slider de la interfaz.
- Se supone que el brazo sigue exactamente la aceleración comandada (no se modela el torque del motor).
- **Los parámetros del swing-up** (`SW_*` en `parametros.py`) se eligieron barriendo combinaciones en simulación;
  son sensibles: un mal ajuste hace que el brazo choque con el límite o que nunca capture. Rehacerlos con el
  motor real.
- El LQR usa el estado completo sin ruido. En el sistema real $\dot\alpha$ vendrá de derivar el encoder
  y $\theta$ de contar pasos (puede derivar); un observador queda como mejora futura.
- El LQR se calcula con el modelo lineal; con ángulos grandes el sistema real es no lineal.
- Las ganancias de PID y LQR de `parametros.py` son un punto de partida razonable para estos parámetros, no un
  óptimo: ver `../sintonizacion/`.
