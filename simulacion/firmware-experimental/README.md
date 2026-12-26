# Firmware experimental (ESP32)

Firmware en C++ (Arduino + PlatformIO) para el ESP32: lee el encoder del péndulo, mueve el brazo con un
Nema 17 + A4988 y corre el lazo de control a 200 Hz con **swing-up**, **PID** y **LQR**.

> ⚠️ **Este no es el firmware del prototipo.** El que se usa en el montaje real está en
> [`prototipo/sintonia-matlab/`](../../prototipo/sintonia-matlab/README.md). Este compila y su lógica de control se
> comparó con la simulación, pero **no se ha probado en el montaje**. Antes de energizar el motor, revisa la
> lista de comprobaciones del final.

## Estructura

| Archivo | Qué hace |
|---|---|
| `platformio.ini` | Placa `esp32dev`, plataforma `espressif32` 6.x (Arduino-ESP32 2.x), monitor a 921600 baudios |
| `include/config.h` | Pines, pasos/vuelta, cuentas/vuelta, inversión de signos, tiempos |
| `include/parametros_sim.h` | **Generado** desde `simulacion/parametros.py`: ganancias PID, K y P del LQR, parámetros del swing-up |
| `src/encoder.cpp` | Encoder en cuadratura 4× con el periférico **PCNT** (4000 cuentas/vuelta) |
| `src/motor.cpp` | STEP/DIR del A4988 con una **ISR de temporizador de hardware** (acumulador de fase, sin `delay()`) |
| `src/controlador.cpp` | PID, LQR y swing-up (sin dependencias de Arduino; igual que `simulacion/controladores.py`) |
| `src/main.cpp` | Tarea FreeRTOS a 200 Hz, máquina de estados, seguridad, comandos y telemetría por Serial |
| `pruebas/host_controlador.cpp` | Arnés para correr `controlador.cpp` en el PC y compararlo con Python |

## Compilar y subir

Con la extensión **PlatformIO** de VS Code (abre la carpeta `simulacion/firmware-experimental/`), o desde la terminal:

```powershell
cd simulacion/firmware-experimental
pio run                      # compilar
pio run -t upload            # subir al ESP32 (por USB)
pio device monitor           # monitor serie a 921600 baudios
```

> Si `pio` no se reconoce, está en `%USERPROFILE%\.platformio\penv\Scripts\pio.exe`.
> La primera compilación descarga el toolchain del ESP32 (varios cientos de MB).

## Cómo funciona

```
 Encoder 1000 PPR ──► PCNT ──► α (ángulo del péndulo)
                                   │
 pasos contados ──► θ (brazo)      ▼
 integral de u ───► θ̇        ┌─────────────┐   u = θ̈    ┌─────────────┐  f = |θ̇|·3200/2π
                             │ swing-up /  │ ─────────► │ ∫ u·dt → θ̇ │ ──────────────────► ISR STEP/DIR
                             │ PID / LQR   │            └─────────────┘     (temporizador a 20 kHz)
                             └─────────────┘
                              lazo a 200 Hz
```

- **Estado:** α viene del encoder (se declara **α = π al encender**: péndulo colgando y quieto). α̇ es la
  derivada filtrada del encoder. θ se obtiene **contando los pasos** que da la ISR; θ̇ es la velocidad
  comandada (la integral de $u$), no una medición.
- **Pulsos:** la ISR corre a 20 kHz y suma un incremento a un acumulador de 32 bits; cada vez que desborda
  da un paso (pulso de 50 µs). La frecuencia de pasos máxima es 9 kHz. Al invertir el sentido, DIR cambia un
  tick antes del siguiente paso.
- **Modos:** `ESPERA` (motor apagado) → `SWINGUP` → `BALANCEO`, y `FALLO` si salta una protección.
- **Balanceo:** PID sobre α por defecto; el LQR queda listo para activarse con el comando `l`.

## Seguridad

| Protección | Cuándo actúa |
|---|---|
| Motor apagado (`FALLO`) | \|α\| > 20° **solo en modo balanceo** (en swing-up el péndulo debe recorrer todo el rango) |
| Motor apagado (`FALLO`) | \|θ\| > 180° en cualquier modo |
| Motor apagado (`FALLO`) | El swing-up no captura en 15 s |
| Paro manual | Comando `x` por Serial, en cualquier momento |
| Arranque seguro | El motor arranca deshabilitado y no se mueve hasta recibir `g` |
| Saturaciones | $u$ ≤ 120 rad/s² y \|θ̇\| ≤ 15 rad/s (misma limitación que en la simulación) |

## Comandos por Serial (921600 baudios, terminar con Enter)

| Comando | Acción |
|---|---|
| `g` | Iniciar: swing-up (o balanceo directo si el péndulo ya está casi vertical) |
| `x` | Paro: motor apagado |
| `h` | *Home*: declara θ = 0 y α = π (solo en reposo) |
| `p` / `l` | Balanceo con PID / con LQR |
| `kp <v>`, `ki <v>`, `kd <v>` | Ajustar las ganancias del PID en caliente (ej. `kp 250`) |
| `?` | Estado actual |

**Procedimiento de arranque:** (1) con el motor sin energía, coloca el brazo en la posición *home* (centrado) y
deja el péndulo colgando en reposo; (2) enciende; (3) si hace falta, `h`; (4) `g`.

## Telemetría

Con el lazo en marcha se imprime a 50 Hz una línea CSV (las líneas que empiezan con `#` son avisos):

```
t_ms,modo,alfa_deg,alfad_rad_s,theta_deg,thetad_rad_s,u_rad_s2,f_pasos_hz
```

`modo`: 0 = ESPERA, 1 = SWINGUP, 2 = BALANCEO, 3 = FALLO. Para graficar: guardar la salida en un `.csv`
(quitando las líneas `#`) y abrirla con Python/Excel, o usar el *Serial Plotter* de alguna extensión de VS Code.

## Verificación hecha sin hardware

1. **Compila** con `pio run` sin advertencias (`-Wall -Wextra`): RAM 6.6 %, flash 24.1 % (plataforma `espressif32` 6.13, Arduino-ESP32 2.0.17).
2. **La lógica de control coincide con la simulación**: `simulacion/verificar_firmware.py` compila
   `controlador.cpp` para el PC y compara con Python miles de estados aleatorios (LQR, V(x), captura, swing-up,
   PID, límite de $u$, `envolver`):

```powershell
cd simulacion
.\.venv\Scripts\python.exe verificar_firmware.py      # necesita g++/clang++ o: pip install ziglang
```

Si cambias algo en `simulacion/parametros.py`, regenera los parámetros del firmware:

```powershell
cd simulacion
.\.venv\Scripts\python.exe exportar_firmware.py
```

## Pendiente antes de energizar el motor (NO verificado en hardware)

- [ ] **Signos:** comprobar que +θ gira el brazo en sentido antihorario visto desde arriba (si no, `DIR_INVERTIDA`) y
  que inclinar el péndulo hacia +θ **aumenta** α (si no, `ENCODER_INVERTIDO`). Ver `config.h`.
- [ ] **Cuentas del encoder:** girar el encoder una vuelta y ver que son ≈ 4000 cuentas; girarlo **más de 8 vueltas
  seguidas** en un sentido y comprobar que el conteo no da un salto (el código recupera el reinicio del contador de
  hardware en ±32000, pero ese comportamiento no está probado en el chip real).
- [ ] **Pulsos STEP:** con osciloscopio o analizador lógico, verificar el ancho de pulso (~50 µs) y que no se pierdan pasos
  hasta ~7.6 kHz. Ajustar `U_MAX`/`W_MAX` a lo que el motor entregue de verdad (el torque cae con la velocidad).
- [ ] **Ruido de α̇:** el LQR de la simulación usa α̇ ideal; en el firmware sale de derivar el encoder (resolución de
  0.0016 rad). Revisar `N_EST` en `config.h` y, si hace falta, agregar un observador.
- [ ] **Tiempo del lazo:** el contador `sobretiempos` (comando `?`) debe quedar en 0.
- [ ] **Encoder a 5 V:** el ESP32 tolera 3.3 V en sus pines; usar adaptación de niveles (ver `hardware/README.md`).
- [ ] **Swing-up:** probar primero con `U_MAX` reducido y alguien listo con el paro (`x`) o la fuente. Los parámetros
  `SW_*` salen de simulación y son sensibles.

## TODO: interfaz web WiFi para ajustar ganancias

**Pendiente, no implementado.** Idea para una fase posterior:

- Servidor HTTP en una tarea aparte (por ejemplo `ESPAsyncWebServer`) en modo punto de acceso o conectado a la red.
- Una página con sliders de Kp/Ki/Kd, selector PID/LQR, botones *Iniciar / Paro / Home* y una gráfica en vivo
  (por ejemplo con plotly.js, igual que la interfaz de la simulación).
- Debe escribir en `g_pid`, `g_usaLQR` y `g_comando` (en `main.cpp`), exactamente igual que hoy hace el comando Serial.
- Cuidar que WiFi no afecte el lazo de 200 Hz: la tarea de control tiene prioridad alta y corre en el núcleo 1.
