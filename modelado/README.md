# Modelado matemático

Este documento deduce el modelo del péndulo invertido rotatorio, lo linealiza y obtiene la función de
transferencia, los polos y el espacio de estados.

## 1. Convenciones

| Símbolo | Significado | Unidad |
|---|---|---|
| $\theta$ | Ángulo del brazo en el plano horizontal | rad |
| $\alpha$ | Ángulo del péndulo medido desde la **vertical hacia arriba** ($\alpha = 0$ es el punto de equilibrio inestable) | rad |
| $u = \ddot{\theta}$ | Aceleración angular del brazo (entrada de control) | rad/s² |
| $r$ | Longitud del brazo (eje del motor → pivote del péndulo) | m |
| $L$, $m$ | Longitud y masa de la varilla | m, kg |
| $l = L/2$ | Distancia del pivote al centro de masa | m |
| $J_0 = \tfrac{1}{3} m L^2$ | Inercia de la varilla respecto al pivote | kg·m² |
| $b$ | Fricción viscosa en el pivote del péndulo | N·m·s/rad |
| $g$ | Gravedad (9.81) | m/s² |

**Signos (importante):**

- $\theta$ **positivo** = giro antihorario visto desde arriba. Un $u > 0$ acelera el brazo en sentido $+\theta$.
- $\alpha$ **positivo** = el péndulo se inclina hacia el lado **tangencial** al que se mueve el extremo del brazo cuando
  $\dot{\theta} > 0$ (es decir, hacia donde apunta $+\theta$).
- Consecuencia: acelerar el brazo hacia $+\theta$ empuja el pivote y hace que el péndulo **se incline hacia atrás**
  (disminuye $\alpha$), lo que explica el signo negativo del término en $u$. Para corregir una caída hacia $+\alpha$
  hay que mover el brazo hacia $+\theta$ (con $u > 0$).

## 2. Deducción por Lagrange

Sea $\mathbf{e}_r$ el vector radial del brazo, $\mathbf{e}_t$ el tangencial (sentido $+\theta$) y $\mathbf{e}_z$ la
vertical. El pivote está en $r\,\mathbf{e}_r$ y el centro de masa de la varilla en

$$
\mathbf{p}_{cm} = r\,\mathbf{e}_r + l\sin\alpha\,\mathbf{e}_t + l\cos\alpha\,\mathbf{e}_z
$$

Como $\dot{\mathbf{e}}_r = \dot{\theta}\,\mathbf{e}_t$ y $\dot{\mathbf{e}}_t = -\dot{\theta}\,\mathbf{e}_r$:

$$
\mathbf{v}_{cm} = (r\dot{\theta} + l\cos\alpha\,\dot{\alpha})\,\mathbf{e}_t - l\sin\alpha\,\dot{\theta}\,\mathbf{e}_r - l\sin\alpha\,\dot{\alpha}\,\mathbf{e}_z
$$

$$
|\mathbf{v}_{cm}|^2 = r^2\dot{\theta}^2 + 2rl\cos\alpha\,\dot{\theta}\dot{\alpha} + l^2\dot{\alpha}^2 + l^2\sin^2\alpha\,\dot{\theta}^2
$$

**Energía cinética.** Se suma la traslación del centro de masa y la rotación de la varilla alrededor de él, con
$I_c = \tfrac{1}{12} m L^2$ (las componentes de velocidad angular perpendiculares a la varilla son $\dot{\alpha}$ y
$\dot{\theta}\sin\alpha$):

$$
T = \tfrac{1}{2} m |\mathbf{v}_{cm}|^2 + \tfrac{1}{2} I_c\left(\dot{\alpha}^2 + \dot{\theta}^2\sin^2\alpha\right)
$$

Usando $J_0 = I_c + m l^2$:

$$
T = \tfrac{1}{2} m r^2\dot{\theta}^2 + m r l\cos\alpha\,\dot{\theta}\dot{\alpha} + \tfrac{1}{2} J_0\dot{\alpha}^2 + \tfrac{1}{2} J_0\sin^2\alpha\,\dot{\theta}^2
$$

**Energía potencial y Lagrangiano:**

$$
V = m g l\cos\alpha \qquad\qquad \mathcal{L} = T - V
$$

**Ecuación de Euler-Lagrange para $\alpha$**, con la fricción como fuerza generalizada $Q_\alpha = -b\,\dot{\alpha}$:

$$
\frac{d}{dt}\frac{\partial\mathcal{L}}{\partial\dot{\alpha}} - \frac{\partial\mathcal{L}}{\partial\alpha} = -b\,\dot{\alpha}
$$

con

$$
\frac{\partial\mathcal{L}}{\partial\dot{\alpha}} = m r l\cos\alpha\,\dot{\theta} + J_0\dot{\alpha}
\qquad
\frac{\partial\mathcal{L}}{\partial\alpha} = -m r l\sin\alpha\,\dot{\theta}\dot{\alpha} + J_0\sin\alpha\cos\alpha\,\dot{\theta}^2 + m g l\sin\alpha
$$

Los términos $m r l \sin\alpha\,\dot{\theta}\dot{\alpha}$ se cancelan y, con $\ddot{\theta} = u$, queda el **modelo no lineal**:

$$
\boxed{\ddot{\alpha} = \frac{m g l\sin\alpha + J_0\sin\alpha\cos\alpha\,\dot{\theta}^2 - m l r\cos\alpha\,u - b\,\dot{\alpha}}{J_0}}
$$

> **Nota:** como el motor es paso a paso, se supone que el brazo sigue exactamente la aceleración comandada
> ($\ddot{\theta} = u$). Por eso no se modela la dinámica del brazo (inercia del brazo, torque del motor); el
> límite real está en la aceleración máxima que el motor puede entregar sin perder pasos.

## 3. Linealización alrededor de $\alpha = 0$, $\dot{\theta} = 0$

Para ángulos pequeños: $\sin\alpha \approx \alpha$, $\cos\alpha \approx 1$, y el término $\dot{\theta}^2$ es de segundo
orden y se descarta:

$$
\ddot{\alpha} = \frac{m g l}{J_0}\,\alpha - \frac{b}{J_0}\,\dot{\alpha} - \frac{m l r}{J_0}\,u
$$

Para la varilla uniforme ($l = L/2$, $J_0 = \tfrac{1}{3} m L^2$):

$$
\boxed{\ddot{\alpha} = a\,\alpha - c\,\dot{\alpha} - k\,u}
\qquad
a = \frac{3g}{2L},\quad k = \frac{3r}{2L},\quad c = \frac{b}{J_0} = \frac{3b}{m L^2}
$$

**Valores de prueba** ($L = 0.30$ m, $r = 0.10$ m, $m = 0.05$ kg, $g = 9.81$ m/s², $b = 0.001$):

| Parámetro | Valor |
|---|---|
| $J_0$ | $1.5\times10^{-3}$ kg·m² |
| $a$ | $49.05$ s⁻² |
| $k$ | $0.5$ (adimensional) |
| $c$ | $0.667$ s⁻¹ |

## 4. Función de transferencia

Con condiciones iniciales nulas, aplicando Laplace a $\ddot{\alpha} = a\alpha - c\dot{\alpha} - k u$:

$$
G_\alpha(s) = \frac{\alpha(s)}{U(s)} = \frac{-k}{s^2 + c\,s - a}
\qquad\qquad
G_\theta(s) = \frac{\theta(s)}{U(s)} = \frac{1}{s^2}
$$

Con los valores de prueba:

$$
G_\alpha(s) = \frac{-0.5}{s^2 + 0.667\,s - 49.05}
$$

## 5. Polos

Los polos de $G_\alpha$ salen de $s^2 + c\,s - a = 0$:

$$
s = \frac{-c \pm \sqrt{c^2 + 4a}}{2} \approx +6.68\ \text{s}^{-1},\quad -7.35\ \text{s}^{-1}
$$

Hay un **polo real positivo** (inestable): el péndulo cae con constante de tiempo $\approx 1/6.68 \approx 0.15$ s.
Esto fija el requisito mínimo para el lazo de control: a 200 Hz (5 ms) hay margen de sobra.

El sistema completo de 4 estados tiene polos en $\{0,\ 0,\ +6.68,\ -7.35\}$: los dos polos en el origen
corresponden al brazo ($\theta$ es una doble integral de $u$), que no está acotado por sí mismo.

## 6. Espacio de estados

Con $\mathbf{x} = [\theta,\ \dot{\theta},\ \alpha,\ \dot{\alpha}]^T$ y entrada $u = \ddot{\theta}$:

$$
\dot{\mathbf{x}} = A\mathbf{x} + B u,\qquad
A = \begin{bmatrix} 0 & 1 & 0 & 0 \\ 0 & 0 & 0 & 0 \\ 0 & 0 & 0 & 1 \\ 0 & 0 & a & -c \end{bmatrix},\qquad
B = \begin{bmatrix} 0 \\ 1 \\ 0 \\ -k \end{bmatrix}
$$

Salidas medidas: $\alpha$ (encoder del péndulo) y $\theta$ (estimado contando pasos):

$$
C = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 0 & 1 & 0 \end{bmatrix}
$$

Las velocidades $\dot{\theta}$ y $\dot{\alpha}$ se obtienen en el firmware (integrando $u$ y derivando/filtrando $\alpha$).

**Controlabilidad:** el par $(A, B)$ es controlable porque $B$ excita tanto al brazo como al péndulo; ese
resultado se verificará numéricamente en la simulación (Fase 2).

## 7. Conversión a unidades del motor

- Pasos por vuelta con microstepping 1/16: $200 \times 16 = 3200$ → $\theta = \dfrac{2\pi}{3200}\,N_{pasos}$
- Cuentas del encoder en cuadratura: $1000 \times 4 = 4000$ → $\alpha = \dfrac{2\pi}{4000}\,N_{cuentas}$
- La frecuencia de pasos es $f = \dfrac{3200}{2\pi}\,|\dot{\theta}|$, con $\dot{\theta}$ obtenida integrando $u$.
