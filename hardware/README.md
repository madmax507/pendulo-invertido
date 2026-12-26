# Hardware

Componentes y conexiones del prototipo construido. Para el orden de montaje, sigue la [guía](../GUIA.md).

![Plano de conjunto acotado en milímetros](../documentos/imagenes/plano.png)

## Lista de componentes

| Componente | Cantidad | Modelo usado y notas |
|---|---|---|
| Microcontrolador | 1 | ESP32 DevKit (ESP-WROOM-32), USB-C |
| Motor paso a paso | 1 | StepperOnline 17HE15-1504S: NEMA 17 bipolar, 1.8° por paso, 1.5 A, 42 N·cm |
| Driver | 1 | A4988 con disipador |
| Encoder | 1 | C38S6G5-1000Z-G24N: 1000 P/R, salida NPN de colector abierto, 5 a 24 V, eje de 6 mm |
| Fuente | 1 | Conmutada de 12 V |
| Capacitor electrolítico | 1 | 100 µF, 25 V o más, entre VMOT y GND, cerca del driver |
| Resistencias | 2 y 1 | Dos de 2.2 kΩ (señales del encoder) y una de 10 kΩ (ENABLE) |
| Rodamiento | – | El brazo no tiene alojamiento para uno aparte: su agujero de 20.6 mm deja pasar el frente del encoder |
| Tornillos M3 | 15 | De 6, 8 y 12 mm; ver [tornillería](#tornillería) |
| Tuercas M3 | 6 | 4 para la base y 2 para el brazo |
| Placa perforada, borneras y cables | | |

### Piezas impresas en PLA

| Pieza | Medidas [mm] |
|---|---|
| Base | 150 × 110 × 10 |
| Torre | 76 × 76 × 173 |
| Brazo | 67 × 39 × 60 |
| Adaptador D2 (encoder a varilla) | 18 × 14 × 20 |
| Varilla | 150 × 18 × 8 |

Los archivos de las cinco piezas están en [`piezas/`](piezas/README.md).

### Tornillería

Todo es M3: **15 tornillos y 6 tuercas**.

| Unión | Tornillos | Tuercas | Dónde va la tuerca |
|---|---|---|---|
| Torre con base | 4 de M3 × 12 | 4 | Hueco hexagonal bajo la base |
| Motor con torre | 4 de M3 × 6 | – | Rosca en el motor |
| Encoder con brazo | 3 de M3 × 6 | – | Rosca en el encoder |
| Brazo con eje del motor | 2 de M3 × 8 | 2 | Ranuras en el cuello del brazo |
| Varilla con adaptador D2 | 2 de M3 × 12 | – | Rosca directo en los agujeros de 2.8 mm del adaptador |

Para comprar: 6 de M3 × 12, 2 de M3 × 8, 7 de M3 × 6 y 6 tuercas M3.

Las cantidades y los espesores están **medidos** en los modelos 3D. Los largos están **calculados** a partir de
ellos, no comprobados en el prototipo:

| Unión | Medido en los modelos | Por qué ese largo |
|---|---|---|
| Torre con base | 3 mm de la torre + 7 mm de la base, y hueco de 3 mm para la tuerca (5.7 mm entre caras) | 10 mm de material y 2 mm dentro de la tuerca, sin salir por debajo |
| Motor con torre | Pared de 3 mm; agujeros a 31 mm | La [hoja de datos](https://files.omc-stepperonline.com/17HE15-1504S_Full_Datasheet.pdf) da 4 mm de rosca como mínimo; un tornillo de más de 7 mm puede chocar con el fondo |
| Encoder con brazo | Pared de 3 mm; agujeros en un círculo de 30 mm | Quedan 3 mm dentro del encoder; confirma la profundidad de rosca del tuyo |
| Brazo con eje del motor | 6.4 y 6.9 mm desde fuera hasta el eje; ranuras de 2.7 mm | Llega al eje y lo aprieta |
| Varilla con adaptador D2 | 8 mm de la varilla + 4 mm del adaptador; agujeros separados 12 × 14 mm | 12 mm en total |

La base tiene además dos agujeros de 4.5 mm en las esquinas para atornillarla a una mesa (2 de M4, opcionales).
El prototipo se sujetó con una prensa.

## Conexiones

![Diagrama de conexiones](../documentos/imagenes/circuito.png)

| De | A |
|---|---|
| Encoder A (verde) | GPIO 32, con 2.2 kΩ a 3V3 |
| Encoder B (blanco) | GPIO 33, con 2.2 kΩ a 3V3 |
| Encoder rojo / negro | 5 V (VIN) / GND |
| Encoder Z | Sin conectar |
| A4988 STEP / DIR | GPIO 25 / GPIO 26 |
| A4988 ENABLE | GPIO 27, con 10 kΩ a 3V3 (motor apagado al arrancar) |
| A4988 MS1, MS2, MS3 | 3V3 (1/16 de paso) |
| A4988 RESET | Unido a SLEEP |
| A4988 VDD / VMOT | 3V3 / 12 V |
| A4988 1A-1B y 2A-2B | Una bobina del motor en cada par; identifícalas con el multímetro |
| GND | Común a ESP32, driver, encoder y fuente |

> ⚠️ Los pines del ESP32 soportan 3.3 V como máximo. Este encoder solo conecta la señal a tierra, por eso
> basta con las resistencias a 3.3 V. Si usas otro que entregue 5 V, necesitas un convertidor de nivel.
> Confirma los colores de los cables en la hoja de datos de tu encoder.

<p align="center"><img src="../documentos/imagenes/electronica.jpg" width="480" alt="ESP32 y A4988 montados en placa perforada"></p>

### Ajuste de corriente del A4988

Ajusta el potenciómetro antes de conectar el motor. El voltaje de referencia depende de la resistencia
de sensado del módulo ($R_s$):

$$
V_{ref} = I_{max} \cdot 8 \cdot R_s
$$

En el prototipo se limitó a 1 A por fase. Según tu módulo, eso equivale a:

| $R_s$ | $V_{ref}$ para 1 A |
|---|---|
| 0.05 Ω | 0.40 V |
| 0.068 Ω | 0.54 V |
| 0.1 Ω | 0.80 V |

**Nunca** conectes ni desconectes el motor con el driver encendido.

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
