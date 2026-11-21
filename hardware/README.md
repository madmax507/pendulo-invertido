# Hardware

> 🚧 El hardware **aún no está comprado**. Esta lista y los pines son una propuesta de diseño y deben
> validarse con los componentes reales (hojas de datos) antes de conectar.

## Créditos del diseño mecánico

El diseño mecánico (brazo, soporte del péndulo, etc.) está basado en:

**Arduino UNO Q Inverted Pendulum PID UI** — Arduino Project Hub
<https://projecthub.arduino.cc/Arduino_Genuino/arduino-uno-q-inverted-pendulum-pid-ui-e8833f>

Según la información de ese proyecto, está publicado bajo **GPL-3.0 o posterior**. Por eso, cualquier archivo
mecánico derivado (piezas 3D, planos) que se agregue a esta carpeta debe:

1. Indicar claramente que es una obra derivada del proyecto original, con el enlace de arriba.
2. Conservar la licencia GPL-3.0+ (este repositorio usa GPL-3.0, ver [`../LICENSE`](../LICENSE)).
3. Documentar los cambios realizados respecto al original.

**TODO:** al descargar los archivos originales, confirmar la autoría y la licencia exactas en la página del
proyecto y anotarlas aquí.

## Lista de componentes

| # | Componente | Cantidad | Notas |
|---|---|---|---|
| 1 | Microcontrolador ESP32 (DevKit) | 1 | Usa el periférico PCNT para el encoder |
| 2 | Motor paso a paso Nema 17 | 1 | Verificar corriente nominal de la bobina |
| 3 | Driver A4988 | 1 | Microstepping 1/16 → 3200 pasos/vuelta |
| 4 | Encoder incremental **C38S6G5-1000Z-G24N** (1000 PPR, A/B/Z, salida NPN colector abierto, 5–24 V) | 1 | 4000 cuentas/vuelta en cuadratura; necesita pull-ups a 3V3 (ver conexiones) |
| 5 | Fuente 12 V / 2 A | 1 | Alimenta el motor (VMOT) |
| 6 | Convertidor reductor (buck) 12 V → 5 V | 1 | Para alimentar el ESP32 y el encoder desde la misma fuente |
| 7 | Capacitor electrolítico 100 µF (≥ 25 V) | 1 | Entre VMOT y GND del A4988, lo más cerca posible del driver |
| 8 | Estructura mecánica impresa / ensamblada | — | Basada en el proyecto original (ver créditos) |
| 9 | Cables, protoboard o placa perforada, conectores | — | |

## Conexiones propuestas

### ESP32 ↔ A4988

| Señal | Pin ESP32 | Pin A4988 | Comentario |
|---|---|---|---|
| STEP | GPIO 25 | STEP | Pulsos generados por hardware/timer |
| DIR | GPIO 26 | DIR | Sentido de giro |
| ENABLE | GPIO 27 | ENABLE | Activo en bajo; permite apagar el motor por seguridad. **Recomendado:** resistencia de 10 kΩ de ENABLE a 3V3, para que el driver quede deshabilitado mientras el ESP32 arranca y el pin aún flota |
| 3V3 | 3V3 | VDD | Alimentación lógica |
| GND | GND | GND (lógica) | Tierra común |
| — | — | MS1, MS2, MS3 → VDD | Los tres en alto = 1/16 de paso |
| — | — | RESET ↔ SLEEP | Puenteados entre sí |
| — | — | VMOT / GND | 12 V de la fuente + capacitor de 100 µF |
| — | — | 1A, 1B, 2A, 2B | Bobinas del motor (verificar pares con multímetro) |

### ESP32 ↔ encoder (C38S6G5-1000Z-G24N)

Salida **NPN de colector abierto**: el encoder solo conecta la señal a GND, nunca entrega voltaje. El nivel
alto lo pone la resistencia de pull-up, así que con pull-ups a **3V3** las señales son seguras para el ESP32
aunque el encoder se alimente a 5 V o 12 V.

| Cable (colores habituales; confirmar con la etiqueta) | Señal | Conexión |
|---|---|---|
| Rojo | Vcc (5–24 V) | 5 V (pin VIN/5V del DevKit o salida del buck) |
| Negro | 0 V | GND del ESP32 |
| Verde | Fase A | GPIO 32 + resistencia de 2.2 kΩ a 3V3 |
| Blanco | Fase B | GPIO 33 + resistencia de 2.2 kΩ a 3V3 |
| Amarillo | Fase Z (índice, 1 pulso/vuelta) | Sin usar (aislar la punta) |
| Malla (sin forro) | Blindaje | GND |

> ⚠️ **Nunca** poner los pull-ups a 5 V: los pines del ESP32 toleran 3.3 V como máximo. Los pull-ups internos
> (~45 kΩ) son demasiado débiles para 1000 PPR con cable largo; usar los externos.
>
> Para probarlo solo, sin motor: `firmware/pruebas/prueba_encoder/prueba_encoder.ino` (IDE de Arduino, 115200 baudios).

### Ajuste de corriente del A4988

Antes de conectar el motor, ajustar el potenciómetro del driver para limitar la corriente a la nominal del
Nema 17. La fórmula depende de la resistencia de sensado del módulo ($R_s$):

$$
V_{ref} = I_{max} \cdot 8 \cdot R_s
$$

Verificar el valor de $R_s$ de la placa comprada (0.05 Ω o 0.068 Ω son habituales). **Nunca** conectar o
desconectar el motor con el driver energizado.

## Esquema eléctrico

**Pendiente.** Se agregará un esquema (por ejemplo, en KiCad) cuando se confirmen los componentes definitivos.
