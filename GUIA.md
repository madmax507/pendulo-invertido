# Guía para replicar el péndulo

Pasos para construir el péndulo, cargar el programa y equilibrarlo con la **versión final, que usa MATLAB**. Los detalles de diseño están en el
[informe](documentos/informe_furuta.pdf).

## 1. Consigue los materiales

La lista completa, con los modelos usados, está en [`hardware/`](hardware/README.md#lista-de-componentes).
También necesitas:

- Una computadora con **MATLAB** (probado en R2026b; la aplicación no usa toolboxes).
- **Arduino IDE** con el paquete *esp32 by Espressif Systems* 3.x (probado con 3.3.12).
- Un multímetro, para ajustar la corriente del driver.
- Una prensa, para sujetar la base a la mesa.

## 2. Arma la estructura

<p align="center"><img src="documentos/imagenes/vista-explotada.jpg" width="420" alt="Vista explotada con las siete piezas numeradas"></p>

Imprime las piezas de [`hardware/piezas/`](hardware/piezas/README.md); el prototipo usa PLA. La varilla
está en formato de Fusion y hay que exportarla antes de imprimir.

Necesitas 15 tornillos M3 y 6 tuercas M3. Los largos salen de los modelos 3D y se explican en
[tornillería](hardware/README.md#tornillería).

1. Fija la torre (2) sobre la base (1) con 4 tornillos M3 × 12 y 4 tuercas, que entran por debajo de la base.
2. Monta el motor (3) dentro de la torre, con el eje hacia arriba, y fíjalo con 4 tornillos M3 × 6.
3. Mete 2 tuercas en las ranuras del cuello del brazo (4), colócalo en el eje del motor y apriétalo con
   2 tornillos M3 × 8.
4. Fija el encoder (5) en el brazo con 3 tornillos M3 × 6.
5. Une la varilla (7) al adaptador D2 (6) con 2 tornillos M3 × 12, en los agujeros
   de 2.8 mm, y colócalo en el eje del encoder.
6. Sujeta la base a la mesa con la prensa.
7. Gira el brazo a mano 270° hacia cada lado y comprueba que el cable del encoder no se tensa.

La distancia del eje del motor al péndulo es de 80 mm. Si la cambias, cambian el modelo y las ganancias.

## 3. Conecta la electrónica

<p align="center"><img src="documentos/imagenes/circuito.png" width="720" alt="Diagrama de conexiones entre ESP32, A4988, motor, encoder y fuente"></p>

Sigue la [tabla de conexiones](hardware/README.md#conexiones). Antes de dar 12 V:

- Comprueba que las señales A y B del encoder van con resistencias de 2.2 kΩ a **3.3 V**.
- Comprueba que ESP32, driver, encoder y fuente comparten GND.
- Ajusta la corriente del A4988 a **1 A** o menos, [como se explica aquí](hardware/README.md#ajuste-de-corriente-del-a4988).
- No conectes ni desconectes el motor con el driver encendido.

## 4. Carga el programa en el ESP32

1. En Arduino IDE, abre *Preferencias* y agrega esta URL de gestor de placas:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
2. En el gestor de placas, instala *esp32 by Espressif Systems* 3.x. No hacen falta librerías.
3. Abre [`prototipo/sintonia-matlab/firmware/furuta_sintonia/furuta_sintonia.ino`](prototipo/sintonia-matlab/firmware/furuta_sintonia/furuta_sintonia.ino).
4. Elige la placa **ESP32 Dev Module** y el puerto, y pulsa *Subir*.
5. Cierra el Monitor Serie: solo un programa puede usar el puerto.

Si el ESP32 no aparece como puerto COM, instala el driver USB **CP210x** de Silicon Labs.

## 5. Conecta la aplicación

1. Deja el péndulo colgando quieto.
2. En MATLAB, abre la carpeta `prototipo/sintonia-matlab/matlab` y escribe:

   ```matlab
   app = FurutaApp;
   ```

3. Elige el puerto y pulsa **Conectar**. Después pulsa **Colgando aquí**: el ángulo debe marcar cerca de ±180°.

## 6. Verifica los signos

**No actives el control antes de este paso.** Con un signo invertido, el brazo huye en vez de equilibrar.
Haz los cuatro puntos de la
[sección 3 del manual](prototipo/sintonia-matlab/README.md#3-verificar-signos-antes-de-activar).
En el montaje original hizo falta marcar **Invertir encoder**, y un ESP32 nuevo arranca sin esa opción.

## 7. Equilibra el péndulo

1. Centra el brazo y ten a mano el interruptor de 12 V.
2. En **Juego** elige `0g` y pulsa **Cargar**. Son las ganancias del montaje original sin masa añadida.
3. Pulsa **INICIAR** y sube el péndulo con la mano hasta cerca de la vertical. El control entra solo.
4. Cuando se sostenga bien, prueba a levantarlo desde abajo con **SWING-UP**.

Para apagar el motor en cualquier momento, pulsa **PARO** o la tecla **Esc**.

## 8. Ajusta las ganancias a tu montaje

Si tu varilla pesa o mide distinto, o le agregas una masa:

1. Con el péndulo colgando, pulsa **Medir periodo**, sepáralo entre 15° y 30° y suéltalo.
2. Pulsa **Escalar ganancias**.
3. Guarda el resultado con otro nombre y repite el paso 7.

El porqué de esta regla y los valores obtenidos están en [`sintonizacion/`](sintonizacion/README.md).

## Si algo falla

| Qué pasa | Qué revisar |
|---|---|
| El ESP32 no aparece como puerto | El driver CP210x y el cable USB |
| No conecta | Que el Monitor Serie esté cerrado |
| El brazo huye del péndulo | Los signos (paso 6) |
| El motor vibra o pierde pasos | La corriente del A4988; baja también la fuerza del swing-up |
| El brazo siempre deriva hacia un lado | Repite **Colgando aquí** con el péndulo quieto |
| El swing-up no llega arriba o se pasa | La [tabla del manual](prototipo/sintonia-matlab/README.md#5-swing-up-levantar-el-péndulo-solo) |
