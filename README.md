# Péndulo invertido rotatorio (tipo Furuta)

Proyecto de control para estabilizar una varilla en posición vertical (hacia arriba) usando un brazo
giratorio accionado por un motor paso a paso. Desarrollado como proyecto de Ingeniería Electromecánica,
con fines de **portafolio** y **videos educativos**.

> 🚧 **Proyecto en desarrollo.** El hardware aún no está comprado; por ahora el repositorio contiene
> el modelado y (próximamente) la simulación y el firmware.

<!-- Reemplazar por el GIF de la simulación / del prototipo real cuando exista -->
<p align="center">
  <em>[ Espacio reservado para el GIF de la simulación y del prototipo real ]</em>
</p>

## ¿Qué es?

Un brazo horizontal de radio $r$ gira en el plano horizontal (ángulo $\theta$). En su extremo hay un
péndulo (varilla) libre de girar en un plano vertical (ángulo $\alpha$, medido desde la vertical hacia
arriba). El controlador mueve el brazo para mantener $\alpha \approx 0$.

Como el actuador es un **motor paso a paso**, la entrada del modelo es la **aceleración del brazo**,
$u = \ddot{\theta}$, que el firmware integra para obtener velocidad y, de ahí, frecuencia de pasos.

## Estructura del repositorio

| Carpeta | Contenido |
|---|---|
| [`modelado/`](modelado/README.md) | Deducción por Lagrange, linealización, función de transferencia, polos y espacio de estados |
| [`simulacion/`](simulacion/README.md) | Simulación en Python: sin control, PID, LQR y swing-up desde abajo, gráficas, animación e interfaz interactiva (marimo + plotly) |
| [`firmware/`](firmware/README.md) | Firmware del ESP32 (PlatformIO): encoder por PCNT, pulsos STEP/DIR por temporizador, swing-up, PID y LQR |
| [`prototipo/`](prototipo/README.md) | Montaje real: firmware, aplicación de sintonía en MATLAB y datos de las pruebas |
| [`hardware/`](hardware/README.md) | Lista de componentes, conexiones y créditos del diseño mecánico |
| [`sintonizacion/`](sintonizacion) | Notas y gráficas del ajuste de ganancias |

## Hardware previsto

- ESP32
- Motor Nema 17 + driver A4988 (STEP/DIR), microstepping 1/16 → 3200 pasos/vuelta
- Encoder incremental de 1000 PPR en el péndulo (cuadratura → 4000 cuentas/vuelta)
- Sin encoder en el brazo: $\theta$ se estima contando pasos (puede derivar, por eso se hace *home* al arrancar)
- Fuente de 12 V / 2 A

## Estado del proyecto

| Fase | Descripción | Estado |
|---|---|---|
| 1 | Estructura del repositorio | ✅ Hecha |
| 2 | Simulación en Python (sin control, PID, LQR, swing-up desde abajo) + interfaz marimo/plotly | ✅ Hecha |
| 3 | Firmware ESP32 (PCNT, STEP/DIR, swing-up/PID/LQR, lazo a 200 Hz) | ✅ Compila y su lógica de control coincide con la simulación · ⚠️ sin probar en hardware |
| 4 | Publicación en GitHub | ⏳ Pendiente |
| — | Compra de hardware, montaje y sintonía real | ⏳ Pendiente |
| — | Interfaz web WiFi para ajustar ganancias | 📝 TODO |

## Créditos

El **diseño mecánico** está basado en el proyecto
[Arduino UNO Q Inverted Pendulum PID UI](https://projecthub.arduino.cc/Arduino_Genuino/arduino-uno-q-inverted-pendulum-pid-ui-e8833f)
(Arduino Project Hub), publicado bajo **GPL-3.0 o posterior**. Ver más detalles en
[`hardware/README.md`](hardware/README.md).

## Licencia

Este proyecto se distribuye bajo la licencia **GNU GPL v3.0** (ver [`LICENSE`](LICENSE)), compatible con
la licencia GPL-3.0+ del proyecto original.
