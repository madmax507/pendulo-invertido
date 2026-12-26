# Prototipo real

Código y datos del péndulo de Furuta montado con ESP32, driver A4988 y encoder.

| Carpeta | Contenido |
|---|---|
| [`sintonia-matlab/`](sintonia-matlab/README.md) | **Versión actual:** firmware del ESP32, aplicación de MATLAB para sintonizar (`FurutaApp.m`), pruebas y datos medidos |
| `pendulo-esp32/` y `python/` | Versión anterior: PID en la computadora, por USB |
| `vb/` | Versión anterior: interfaz en Visual Basic (.NET 7) |

- [`INSTALAR_EN_OTRA_PC.txt`](INSTALAR_EN_OTRA_PC.txt): cómo usar la versión actual en otra computadora.
- [`LEEME.txt`](LEEME.txt): conexiones y uso de la versión anterior.

La comunicación serie de la versión anterior viene de
[ShawnHymel/pendulum-pid](https://github.com/ShawnHymel/pendulum-pid) (licencia 0BSD).
