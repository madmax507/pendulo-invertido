# Péndulo de Furuta: sintonía manual desde MATLAB

| Carpeta | Contenido |
|---|---|
| `firmware/furuta_sintonia/` | Sketch del ESP32 (placa *esp32 by Espressif* 3.x, **sin librerías externas**) |
| `matlab/FurutaApp.m` | Interfaz (probada en MATLAB R2026b; la app no usa toolboxes) |
| `pruebas/` | Pruebas del firmware en la PC con un péndulo simulado |

## 1. Conexiones

Son las mismas de tus proyectos anteriores.

| De | A |
|---|---|
| Encoder A (verde) | GPIO 32, con 2.2 kΩ a **3V3** |
| Encoder B (blanco) | GPIO 33, con 2.2 kΩ a **3V3** |
| Encoder rojo / negro | 5 V (VIN) / GND (confirma colores y voltaje en la hoja de datos) |
| Encoder Z | sin conectar |
| A4988 STEP / DIR | GPIO 25 / GPIO 26 |
| A4988 ENABLE | GPIO 27, con 10 kΩ a 3V3 |
| A4988 MS1, MS2, MS3 | 3V3 (1/16 → 3200 pasos por vuelta) |
| A4988 RESET | unido a SLEEP |
| A4988 VDD / VMOT | 3V3 / 12 V, con 100 µF entre VMOT y GND |
| GND | común entre ESP32, driver, encoder y fuente |

- Ajusta la corriente del A4988 (≤ 1 A) **antes** de conectar el motor.
- Las señales A y B nunca deben superar 3.3 V.
- Ten a mano el interruptor de la fuente de 12 V: es el paro que no depende de ningún programa.

## 2. Puesta en marcha

1. Arduino IDE → abre `firmware/furuta_sintonia/furuta_sintonia.ino` → **ESP32 Dev Module** → Subir.
   Cierra el Monitor Serie.
2. Deja el péndulo **colgando quieto** (al encender, esa posición es 180°).
3. En MATLAB:

```matlab
cd sintonia-matlab/matlab     % ajusta la ruta
app = FurutaApp;
```

4. Elige el puerto → **Conectar**. El ángulo debe marcar cerca de ±180°; si no, pulsa **Colgando aquí**.

## 3. Verificar signos ANTES de activar

No pulses INICIAR hasta pasar los cuatro puntos. Las casillas de inversión se guardan en el ESP32.
De fábrica ninguna está marcada (los signos de `furuta_pid.ino`).

1. **Encoder:** da una vuelta completa al péndulo a mano; el ángulo debe volver al mismo valor.
   Arriba debe marcar cerca de 0°.
2. **Motor:** pulsa **Probar motor**. El brazo avanza +30° durante 1 s, espera 2 s y regresa.
   Comprueba que sean unos 30° reales y **anota hacia qué lado se movió primero la punta del brazo**.
3. **Concordancia:** sostén el péndulo casi arriba e inclínalo **hacia ese mismo lado**.
   El ángulo debe ser **positivo**. Si es negativo, marca **Invertir encoder**.
4. **Confirmación:** con Kp = 100, Kd = 10 y lo demás en 0, sujeta el brazo con la vista puesta en él,
   pulsa INICIAR y acerca el péndulo a la vertical sin soltarlo. Al inclinarlo, el brazo debe moverse
   **hacia** el lado en que se inclina. Si huye, pulsa PARO y revisa el punto 3.

Si prefieres que el brazo gire en el otro sentido en la prueba, usa **Invertir motor** y repite el punto 3.

## 4. Cómo funciona una prueba

- **INICIAR** guarda la posición actual del brazo como centro, envía las ganancias en pantalla y queda
  *armado*. Empieza a equilibrar cuando el péndulo está a menos de 8°, casi quieto, durante 100 ms.
- Se apaga solo si: el péndulo pasa de **20°** (salvo con la recuperación activada, sección 5c), el
  brazo llega a **±270°**, o pasan **500 ms** sin mensajes de la PC. Después hay que pulsar INICIAR otra vez.
- **PARO** o la tecla **Esc** apagan en cualquier momento.
- Con el motor apagado el brazo queda libre: céntralo (cable sin torcer) antes de INICIAR.
- **Aplicar** envía las cinco ganancias; con **Envío en vivo** se envían al mover o escribir.
  La columna **En ESP32** muestra lo que realmente está corriendo.
- **Juego:** escribe un nombre (`0g`, `50g`, `100g`...) → **Guardar** / **Cargar**. Se guardan valores
  y rangos en `matlab/juegos_ganancias.json`. Cargar sin envío en vivo requiere **Aplicar**.
- **Exportar** crea un CSV en `matlab/datos/` con tiempo, estado, ángulo, brazo, u, velocidad y las
  ganancias activas en cada muestra. Solo con el motor apagado. Si inicias otra prueba sin exportar,
  la anterior se guarda sola.

## 5. Swing-up (levantar el péndulo solo)

Probado en el péndulo real: tarda unos 2.2 s en subir.

Antes de la primera vez:

- El brazo puede girar hasta **±270°** (tres cuartos de vuelta a cada lado). Con el motor apagado,
  llévalo a mano a esos extremos y comprueba que los cables no se tensan ni se enganchan.
- Despeja el espacio alrededor, asegura el péndulo y ten la mano en el interruptor de 12 V.
- Comprueba que el PID equilibra con las ganancias cargadas (juego `0g`).

Uso:

1. Centra el brazo (cable sin torcer) y deja el péndulo **colgando quieto**.
2. Pulsa **Colgando aquí**.
3. Carga `0g`, deja **Fuerza swing-up** en 3500 (el valor con que abre la app) y pulsa **SWING-UP**.
4. El brazo oscila hasta subir el péndulo; cerca de arriba pasa al PID (estado *EQUILIBRANDO*) y el
   brazo regresa despacio (30°/s) al centro.

Si pasa 6 s bombeando energía sin poder atraparlo (da vueltas o pasa de largo), primero lo **calma**:
le quita energía hasta que oscile abajo con el brazo cerca del centro, y vuelve a empezar. En simulación
esto subió el éxito desde abajo de ~81 % a ~99 % con la masa original.

Se apaga con **PARO** o Esc, al llegar a ±270°, sin comunicación, si no atrapa el péndulo en 30 s, o si
tras atraparlo pasa de 20° (salvo con la recuperación activada, sección 5c).

| Qué pasa | Qué probar |
|---|---|
| No llega arriba | Subir la fuerza de 250 en 250 (máximo 5000) |
| Pasa de largo arriba y se apaga | Bajar la fuerza de 250 en 250 |
| El motor zumba o pierde pasos | Bajar la fuerza y revisar la corriente del A4988 |
| Llega a ±270° | PARO, centrar el brazo, repetir; si se repite, bajar la fuerza |

El 05/12/2026 se ajustó con las pruebas reales: la energía `A` pasó de 109 (valor teórico) a **91**
(valor medido), y `LEVANTAR_PREDICCION_MAX` de 12 a **9**, porque las capturas con predicción mayor de 10°
se caían. En la simulación con el modelo medido, el éxito subió de ~38 % a ~70 %; algún intento fallido
sigue siendo esperable. Con fuerza 3500 funcionó mejor que con 4000. `A` depende de la masa y la
inercia del péndulo: ver la sección 5b. Los demás parámetros del swing-up están en `config.h`.

## 5b. Si cambian la masa o la inercia del péndulo (por ejemplo, en el examen)

Dos cosas dependen del péndulo y hay que adaptarlas, **sin volver a subir el firmware**:

- **A** (fila `A [1/s²]`): la usa el swing-up para calcular la energía. Es g / longitud equivalente
  = (2π / periodo colgando)². Sin masa vale ~91 (periodo 0.66 s). Con más masa abajo, A baja.
- **Kd, Kbp, Kbv (y Ki):** con el mismo Kp, se escalan con A. El modelo del péndulo, con
  `α'' = A·sen α − (r/g)·A·cos α·u`, es el mismo para cualquier masa si se cambia la escala de tiempo, así que:
  **Kp igual, Kd × √(91/A), Kbp × A/91, Kbv × √(A/91), Ki × √(A/91)**.
  En simulación, las ganancias fijas 282/0/25/4/4 se caen con A = 65 (1 de cada 3 intentos); escaladas
  equilibran ~100 % entre A = 45 y 200.

Procedimiento (unos 30 s):

1. **PARO**. Coloca la masa nueva. Deja el péndulo colgando quieto y pulsa **Colgando aquí**.
2. Pulsa **Medir periodo (colgando)**. El motor sostiene el brazo quieto. Separa el péndulo **15–30°** y
   suéltalo sin tocar el brazo. En unos 5 s mide 6 periodos, calcula A, la guarda en el ESP32 y la pone
   en la casilla. Si sale "No se pudo medir el periodo", repite soltándolo desde un poco más arriba.
3. Pulsa **Escalar ganancias**: toma las del juego `0g` (y su A, o 91 si no tiene) y las adapta a la A medida.
4. Escribe el nombre del juego (por ejemplo `150g`) y pulsa **Guardar**: se guardan las ganancias y A.
5. Prueba primero con la mano (**INICIAR**) y después **SWING-UP**. Si no llega arriba o da vueltas,
   ajusta la fuerza como en la tabla de arriba.

**Enviar A** manda a mano el valor de la casilla. **SWING-UP** siempre envía antes las ganancias, la
fuerza y A de la pantalla, así que lo que se ve es lo que corre. Al cargar un juego con A guardada, la
casilla toma ese valor.

Si cambian la inercia del **brazo** (no del péndulo), A no cambia; lo que puede pasar es que el motor
pierda pasos con aceleraciones grandes. Si se oyen golpes o el brazo termina corrido respecto a lo que
marca la app, baja la fuerza del swing-up o revisa la corriente del A4988.

## 5c. Recuperación: si un golpe lo tira, vuelve a subir solo

Casilla **Si se cae, volver a subir** (fila de *Aplicar*). La app recuerda si la dejaste marcada.

- **Desmarcada:** si el péndulo pasa de 20° equilibrando, el motor se apaga (como antes).
- **Marcada:** en vez de apagarse pasa al swing-up sin detener el motor: primero lo **calma** abajo
  (le quita energía y regresa el brazo al centro) y después lo sube y lo atrapa. Se repite con cada
  caída; el mensaje cuenta las recuperaciones y la prueba exportada lo muestra todo seguido.
- El centro del brazo sigue siendo el de INICIAR o SWING-UP, para que el cable no se tuerza.
- Sigue apagándose con **PARO / Esc**, al llegar a **±270°**, sin comunicación, o si no lo atrapa en **30 s**.
- Funciona tanto si empezaste con SWING-UP como con INICIAR (subido con la mano). INICIAR también envía
  la fuerza y A, porque los necesitará si se cae.

**Cuidado:** con la casilla marcada, cuando se cae el brazo empieza a moverse rápido al instante. No
tengas la mano cerca del brazo si vas a soltar el péndulo con INICIAR o a darle un golpe.

En simulación (golpes de 150 a 600 °/s, masas de A = 60 a 140), terminó arriba en ~93 % de los casos,
normalmente en 2–3 s (hasta ~6 s con el péndulo más pesado). Falla sobre todo con A muy baja (péndulo
muy pesado o largo, ~80 %) y a veces el brazo se acerca al límite de ±270°. Probado en el
péndulo real: volvió a la vertical tras cada golpe.

Para probarla: equilibra el péndulo (SWING-UP), marca la casilla y dale un golpecito con un lápiz o
un dedo en la punta, de lado. Empieza suave y ve aumentando. Exporta la prueba.

## 6. En qué orden subir las ganancias

La salida es la aceleración del brazo (°/s²):
`u = Kp·α + Ki·∫α + Kd·dα/dt + Kbp·brazo + Kbv·velocidad_brazo`

Las ganancias finales del prototipo son **282 / 0 / 25 / 4 / 4** (juego `0g`). Los valores siguientes son
puntos de partida para sintonizar desde cero.

**Punto de partida según el modelo** (brazo 8 cm, péndulo 13.5 cm sin masa): **Kp 185, Ki 0, Kd 22,
Kbp 3, Kbv 3**. En ese modelo, Kp por debajo de unos 123 no puede sostenerlo, y con las ganancias del
brazo en 0 el brazo llega a su límite en alrededor de 1 s. Para ajustar con PID Tuner (R2026b con
Control System Toolbox), ejecuta `abrir_pidtuner` en la carpeta `matlab/`.

1. **Todo en 0** excepto **Kd ≈ 15–20**.
2. **Kp:** sube desde 100 de 25 en 25, soltando el péndulo con la mano cerca. Con poco Kp se cae
   siempre (en teoría debe superar g / radio del brazo, unos 100 para 10 cm). Súbelo hasta que se
   sostenga.
3. **Kd:** súbelo si oscila cada vez más; bájalo si el motor zumba o vibra.
4. **Brazo:** cuando se sostenga, el brazo se irá hacia un límite. Pon **Kbp = 1 y Kbv = 1** y súbelos
   juntos hacia 3. Son positivos. En tu simulación anterior, con 8 y 8 ya era inestable.
5. **Ki** al final y solo si hace falta (empieza en 10). Muchas veces se queda en 0.

Referencias de tus proyectos:
- Simulación (`pendulo_invertido`): Kp 300, Ki 100, Kd 28.
- `furuta_pid.ino` mandaba *velocidad*, así que sus números no se copian directo. Aproximadamente:
  **Kp nuevo = Ki viejo**, **Kd nuevo = Kp viejo**, **Kbv nuevo = Kx viejo**. Con sus valores por
  defecto: Kp ≈ 150, Kd ≈ 20. Si guardaste otros con `w`, convierte esos.

**Al agregar masa:** usa el procedimiento de la sección 5b (medir periodo y escalar ganancias) en lugar
de volver a sintonizar desde cero. Si aun así hace falta, afina desde el paso 3.

**Si el brazo siempre deriva hacia el mismo lado:** la vertical está descalibrada. Repite
**Colgando aquí** con el péndulo totalmente quieto.

## 7. Pruebas sin hardware

`pruebas/prueba_firmware.cpp` ejecuta el `.ino` y la lógica real con motor, encoder y péndulo falsos
(42 comprobaciones). Necesita un compilador C++ en Windows; con [Zig](https://ziglang.org), desde
`sintonia-matlab/`:

```powershell
zig c++ -std=c++17 -Ipruebas/falsos -Ifirmware/furuta_sintonia pruebas/prueba_firmware.cpp firmware/furuta_sintonia/nucleo.cpp -o prueba.exe
```

```powershell
./prueba.exe
```

No cubre el PCNT, el generador de pulsos, el puerto serie real ni la interfaz de MATLAB.

Los límites (velocidad 360 °/s, aceleración 5000 °/s², brazo ±270°, captura, caída, comunicación) están en
`firmware/furuta_sintonia/config.h`.
