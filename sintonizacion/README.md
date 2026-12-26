# Sintonización

Ganancias y resultados del prototipo real, tomados del [informe](../documentos/informe_furuta.pdf)
(secciones 7, 10 y 11). Las pruebas en CSV están en
[`prototipo/sintonia-matlab/matlab/datos/`](../prototipo/sintonia-matlab/matlab/datos).

## Ley de control

La salida es la aceleración del brazo, en °/s²:

$$
u = K_p\,\alpha + K_i \int \alpha\,dt + K_d\,\dot\alpha + K_{bp}\,(\theta - \theta_{ref}) + K_{bv}\,\dot\theta
$$

## Ganancias finales

| Juego | A [1/s²] | Kp | Ki | Kd | Kbp | Kbv |
|---|---|---|---|---|---|---|
| Sin masa añadida | 102.2 | 282 | 0 | 25.0 | 4.00 | 4.00 |
| 50 g | 82.0 | 282 | 0 | 27.9 | 3.21 | 3.58 |
| 100 g | 71.3 | 282 | 0 | 29.9 | 2.79 | 3.34 |

Ki quedó en 0 porque la integral competía con el centrado del brazo y lo llevaba a su límite.

## Cómo se llegó a ellas

| Etapa | Kp / Ki / Kd / Kbp / Kbv | Resultado |
|---|---|---|
| PD bajo | 100 / 0 / 10 / 0 / 0 | Se cae en 1 s o menos |
| Subir Kp | 145 / 0 / 10 / 0 / 0 | Se cae en 0.5 s |
| Punto del modelo | 185 / 0 / 22 / 3 / 3 | Sostiene 5 s; el brazo deriva |
| Final | 282 / 0 / 25 / 4 / 4 | Sostiene 104 s, con error RMS de 0.86° |

## Cambio de masa

$A = (2\pi/T_0)^2$ sale del periodo $T_0$ del péndulo colgando, corregido por la amplitud. Con las
ganancias base medidas en $A_0$:

$$
K_p' = K_p,\quad K_d' = K_d\sqrt{A_0/A},\quad K_{bp}' = K_{bp}\,A/A_0,\quad K_{bv}' = K_{bv}\sqrt{A/A_0}
$$

La aplicación hace este cálculo con **Medir periodo** y **Escalar ganancias**.

## Resultados

| Prueba | Tiempo equilibrado | Error RMS |
|---|---|---|
| Sin masa, con golpes y 7 recuperaciones | 376.2 s | 1.49° |
| Sin masa, mejor corrida limpia | 44.7 s | 0.46° |
| 50 g, ganancias escaladas | 44.2 s | 0.37° |

El tiempo típico para levantarlo desde abajo es de 2.2 s.
