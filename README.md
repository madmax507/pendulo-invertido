# Péndulo invertido rotatorio (tipo Furuta)

Proyecto de control para estabilizar una varilla en posición vertical (hacia arriba) usando un brazo
giratorio accionado por un motor paso a paso. Desarrollado como proyecto de Ingeniería Electromecánica,
con fines de **portafolio** y **videos educativos**.

<p align="center">
  <img src="documentos/imagenes/swing-up.gif" width="260" alt="El péndulo sube solo desde abajo y se equilibra">
  <img src="documentos/imagenes/prototipo.jpg" width="333" alt="Prototipo con base y torre impresas, motor, encoder y varilla">
</p>

El prototipo está construido y funciona: se levanta solo desde abajo en unos 2.2 s, se ha mantenido
equilibrado hasta 376 s y se recupera de golpes.

**La versión final usa MATLAB:** el control corre en el ESP32 y desde una aplicación de MATLAB se ajustan las
ganancias y se ven las señales en vivo. Está en [`prototipo/sintonia-matlab/`](prototipo/sintonia-matlab/README.md).

**¿Quieres construir uno? Empieza por la [guía paso a paso](GUIA.md).**

## ¿Qué es?

Un brazo horizontal de radio $r$ gira en el plano horizontal (ángulo $\theta$). En su extremo hay un
péndulo (varilla) libre de girar en un plano vertical (ángulo $\alpha$, medido desde la vertical hacia
arriba). El controlador mueve el brazo para mantener $\alpha \approx 0$.

Como el actuador es un **motor paso a paso**, la entrada del modelo es la **aceleración del brazo**,
$u = \ddot{\theta}$, que el firmware integra para obtener velocidad y, de ahí, frecuencia de pasos.

## Estructura del repositorio

| Carpeta | Contenido |
|---|---|
| [`GUIA.md`](GUIA.md) | Pasos para replicar el péndulo |
| [`hardware/`](hardware/README.md) | Lista de componentes, conexiones, plano, [piezas para imprimir](hardware/piezas/README.md) y créditos del diseño mecánico |
| [`prototipo/`](prototipo/README.md) | **Versión final, con MATLAB:** firmware del ESP32, aplicación y datos de las pruebas |
| [`sintonizacion/`](sintonizacion/README.md) | Ganancias finales, cómo se obtuvieron y resultados |
| [`documentos/`](documentos) | [Informe](documentos/informe_furuta.pdf), [presentación](documentos/presentacion_furuta.pptx) e imágenes |
| [`modelado/`](modelado/README.md) | Deducción por Lagrange, linealización, función de transferencia, polos y espacio de estados |
| [`simulacion/`](simulacion/README.md) | Estudio previo en Python: PID, LQR y swing-up, y un firmware experimental. No hace falta para replicar el péndulo |

## Hardware

- ESP32 DevKit
- Motor NEMA 17 (17HE15-1504S) con driver A4988 a 1/16 de paso: 3200 pasos por vuelta
- Encoder óptico de 1000 P/R en el péndulo: 4000 cuentas por vuelta
- Fuente de 12 V
- Estructura impresa en PLA

El brazo no lleva encoder: su posición se obtiene contando los pasos del motor.

## Resultados

**Proyecto terminado** en diciembre de 2026.

| Medición | Resultado |
|---|---|
| Equilibrio más largo | 376 s, con golpes y 7 recuperaciones |
| Error RMS, mejor corrida sin masa añadida | 0.46° (44.7 s) |
| Error RMS con 50 g y ganancias escaladas | 0.37° (44.2 s) |
| Tiempo típico para levantarse solo | 2.2 s |

El detalle está en [`sintonizacion/`](sintonizacion/README.md) y en el [informe](documentos/informe_furuta.pdf).

## Créditos

El **diseño mecánico** está basado en el proyecto
[Arduino UNO Q Inverted Pendulum PID UI](https://projecthub.arduino.cc/Arduino_Genuino/arduino-uno-q-inverted-pendulum-pid-ui-e8833f)
(Arduino Project Hub), publicado bajo **GPL-3.0 o posterior**. Ver más detalles en
[`hardware/README.md`](hardware/README.md).

## Licencia

Este proyecto se distribuye bajo la licencia **GNU GPL v3.0** (ver [`LICENSE`](LICENSE)), compatible con
la licencia GPL-3.0+ del proyecto original.
