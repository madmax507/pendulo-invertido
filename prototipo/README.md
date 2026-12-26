# Prototipo real

Código y datos del péndulo de Furuta montado con ESP32, driver A4988 y encoder.

| Carpeta | Contenido |
|---|---|
| [`sintonia-matlab/`](sintonia-matlab/README.md) | **Versión actual:** firmware del ESP32, aplicación de MATLAB para sintonizar (`FurutaApp.m`), pruebas y datos medidos |
| `pendulo-esp32/` y `python/` | Versión anterior: PID en la computadora, por USB |
| `vb/` | Versión anterior: interfaz en Visual Basic (.NET 7) |

- [`informe_furuta.pdf`](informe_furuta.pdf): informe del proyecto (diseño, modelo, sintonía y resultados).
- [`presentacion_furuta.pptx`](presentacion_furuta.pptx): presentación del proyecto, con dos videos del prototipo funcionando.
- [`INSTALAR_EN_OTRA_PC.txt`](INSTALAR_EN_OTRA_PC.txt): cómo usar la versión actual en otra computadora.
- [`LEEME.txt`](LEEME.txt): conexiones y uso de la versión anterior.

La comunicación serie de la versión anterior viene de
[ShawnHymel/pendulum-pid](https://github.com/ShawnHymel/pendulum-pid) (licencia 0BSD).

## Resultados

Tomados del informe, con las ganancias finales (Kp 282, Ki 0, Kd 25, Kbp 4, Kbv 4 sin masa añadida):

| Medición | Resultado |
|---|---|
| Equilibrio más largo | 376 s, con golpes y 7 recuperaciones |
| Menor error RMS sin masa añadida | 0.46° (44.7 s) |
| Error RMS con 50 g y ganancias escaladas | 0.37° (44.2 s) |
| Tiempo típico de swing-up | 2.2 s |
