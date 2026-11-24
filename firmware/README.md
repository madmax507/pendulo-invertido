# Firmware (ESP32)

Firmware en C++ (Arduino + PlatformIO) para el ESP32: lee el encoder del péndulo, mueve el brazo con un
Nema 17 + A4988 y corre el lazo de control a 200 Hz con **swing-up**, **PID** y **LQR**.

> ⚠️ **Estado: compila y la lógica de control está verificada contra la simulación, pero NO se ha probado en
> hardware** (aún no está comprado). Ver la lista de comprobaciones pendientes al final antes de energizar el motor.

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

Con la extensión **PlatformIO** de VS Code (abre la carpeta `firmware/`), o desde la terminal:

```powershell
cd firmware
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
| `kp <v>`, `ki <v>`, `kd <v>` | Ajustar las ganancias del PID en caliente (ej. `kp 250`) |
| `a` / `b` | Iniciar / detener la auto-sintonía del PID (con el péndulo balanceando) |
| `k` | Empujón de prueba (en balanceo) |
| `t` | Prueba de motor: el brazo gira ~30° hacia +θ, se detiene y regresa |
| `i` | Invertir el sentido del encoder (se guarda; repetir HOME) |
| `r` / `p` / `l` | Control REF (por defecto) / PID / LQR |
| `bias <v>` | Bias del modo REF |
| `d` / `s` | Ganancias por defecto / guardarlas en la flash (con el motor parado) |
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

## Control REF (por defecto): el algoritmo del proyecto de referencia

El balanceo usa por defecto el algoritmo del proyecto
[Arduino UNO Q Inverted Pendulum PID UI](https://projecthub.arduino.cc/Arduino_Genuino/arduino-uno-q-inverted-pendulum-pid-ui-e8833f),
que usa el mismo encoder (C38S6G5-1000Z-G24N), Nema 17 y A4988, adaptado al ESP32:

```
move_deg = Kp·α + Ki·∫α + Kd·α̇ + bias     (α en grados; tope ±20° por ciclo, ∫α acotada a ±2000 °·s)
```

`move_deg` son los grados que avanza el brazo en cada ciclo (en la referencia, `stepper.move()`); aquí se
convierte en una velocidad objetivo (× 200 Hz) que se sigue con el límite de aceleración del motor. Ganancias
por defecto: **Kp 0.09, Ki 2, Kd 0, Bias 0** (las de la referencia). Su Ki da la *fuerza* y su Kp la
*amortiguación*; con 200 Hz equivalen a Kp ≈ 400 y Kd ≈ 18 del PID en aceleración.

Cambios respecto a la referencia: lazo fijo a 200 Hz con temporizador (allí depende de la velocidad de
`loop()`), encoder a 4000 cuentas/vuelta (allí 1000) y centrado suave del brazo (`REF_KTH`, `REF_KTHI`):
sin él, en simulación el brazo llega al límite en ~11 s (la referencia lo frena con un tope de 360°).
El empujón de prueba en este modo es un golpe de velocidad del brazo.

```bash
g++ -O2 -std=c++17 -Iinclude pruebas/host_ref.cpp src/controlador.cpp -o host_ref
./host_ref 0.09 2 0 1    # 60 s estable; empujón: pico 2.3°, se asienta en 0.6 s
```

El PID en aceleración (`p`) y el LQR (`l`) siguen disponibles; `r` vuelve a REF. Las ganancias de REF y
PID se guardan por separado en la flash, junto con el controlador elegido.

## Interfaz web (computadora o celular)

El ESP32 **siempre** crea su propia red WiFi **`Pendulo-ESP32`** (clave **`pendulo123`**): conéctate y abre
**http://192.168.4.1**. Si pones el WiFi de tu casa en `config.h` (`WIFI_CASA_NOMBRE` / `WIFI_CASA_CLAVE`),
también se conecta a él y la computadora no pierde internet: abre **http://pendulo.local** o la IP que
imprime el Monitor Serie al arrancar.

La página (`src/web.cpp`, sin librerías externas) está pensada para encontrar el PID rápido:

- **Gráfica en vivo** de α, θ y u (5, 10 o 30 s), pausa y exportar CSV.
- **Métricas:** RMS de α, pico, media, frecuencia de oscilación, % de tiempo con el motor al tope y una
  calidad de 0 a 100.
- **Asistente:** diagnostica lo que ve (vibración rápida → baja Kd, oscilación lenta → sube Kd, motor al
  tope → baja ganancias, α descentrado → sube Ki, cae al instante → sube Kp) con un botón *Aplicar*.
- **EMPUJÓN** (comando `k`): suma 60 rad/s² durante 40 ms al brazo (`EMPUJON_U`/`EMPUJON_T` en `config.h`;
  en simulación inclina ~5°). Mide el pico, el tiempo de asentamiento y los rebotes, y guarda cada prueba en
  una tabla que marca la mejor y permite volver a ella con *Usar*.
- Ajuste de ganancias con −10/−2/+2/+10 % y atajos de teclado: `Espacio` paro, `G` iniciar, `K` empujón,
  `H` home, `Q/A` Kp ±5 %, `W/S` Ki ±5 %, `E/D` Kd ±5 %.

## Auto-sintonía del PID

Con el péndulo **ya balanceando con PID**, el botón *Auto-sintonizar* (o el comando `a`) prueba subir y bajar
Kp, Ki y Kd de a uno ("twiddle"). Cada prueba dura 2.5 s y se califica con J = promedio(α²) + 0.02·promedio(α̇²).
Se queda con lo que reduce J y termina en 1–2 minutos (`src/autosintonia.cpp`).

- Si en una prueba |α| pasa de 12°, se descarta y vuelven las mejores ganancias antes del corte de 20°.
- Las ganancias nunca salen de 0.4×–2.5× las de partida.
- Si el péndulo cae o pulsas PARO, se cancela y quedan las mejores encontradas.
- Para conservarlas: **PARO** y luego **Guardar en el ESP32** (o `s` por Serial). Se cargan al encender;
  `r` / *Valores de simulación* vuelve a las de `parametros_sim.h`.

Probado en el PC con el modelo no lineal, ruido y cuantización del encoder:

```bash
g++ -O2 -std=c++17 -Iinclude pruebas/host_autosintonia.cpp src/controlador.cpp src/autosintonia.cpp -o autosint
./autosint 0.6 1 0.6     # parte de Kp y Kd al 60 %: J baja de 8.6e-5 a 8.2e-7
```

**Centrado del brazo en modo PID:** el PID solo mira α, y en esa prueba el brazo derivaba hasta el límite de
±180° en ~35 s. Por eso el modo PID suma `PID_KTH·θ + PID_KTHD·θ̇` (3 y 3, en `config.h`). La simulación de
Python todavía no incluye este término.
