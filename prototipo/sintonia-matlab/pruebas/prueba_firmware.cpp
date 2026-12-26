// Ejecuta en la PC el firmware real (.ino + nucleo.cpp) con un péndulo simulado,
// motor y encoder falsos. Comprueba el protocolo, el control y los cortes de seguridad.
//
// NO sustituye la prueba física: el péndulo es un modelo ideal, con las medidas
// aproximadas del montaje (brazo 8 cm, varilla 13.5 cm).
//
// Compilar desde la carpeta sintonia-matlab (ver README):
//   zig c++ -std=c++17 -Ipruebas/falsos -Ifirmware/furuta_sintonia
//       pruebas/prueba_firmware.cpp firmware/furuta_sintonia/nucleo.cpp -o prueba.exe

#include "Arduino.h"
#include "Preferences.h"

#include "config.h"
#include "encoder.h"
#include "motor.h"

// ------------------------------------- Mundo simulado -------------------------------------
namespace mundo {
constexpr double PI = 3.14159265358979;
double alfa = PI;            // [rad], 0 = arriba
double alfad = 0.0;
bool sostenido = true;       // la mano sujeta el péndulo
double brazo = 0.0;          // [°] según los pasos
double velocidad = 0.0;      // [°/s] orden del firmware
double velAnterior = 0.0;
double velMaxima = 0.0;
bool habilitado = false;

void avanzar(double dt) {
    const double v = habilitado ? velocidad : 0.0;
    const double acel = (v - velAnterior) / dt * PI / 180.0;   // [rad/s²]
    velAnterior = v;
    brazo += v * dt;
    if (sostenido) return;
    // Coeficientes medidos con las pruebas de swing-up del 05/12/2026:
    // alfa'' = G * sin(alfa) - C * cos(alfa) * acel_brazo - rozamiento
    constexpr double G = 91.0;   // g / longitud equivalente [1/s²]
    constexpr double C = 0.57;   // acoplamiento brazo -> péndulo
    constexpr int N = 20;
    for (int i = 0; i < N; ++i) {
        const double a = G * sin(alfa) - C * cos(alfa) * acel - 0.05 * alfad;
        alfad += a * dt / N;
        alfa += alfad * dt / N;
    }
}
}  // namespace mundo

namespace encoder {
void iniciar() {}
int32_t cuentas() {   // arranca en 0 con el péndulo colgando
    return static_cast<int32_t>(lround((mundo::alfa - mundo::PI) / (2 * mundo::PI) * CUENTAS_POR_VUELTA));
}
}  // namespace encoder

namespace motor {
bool g_invertido = false;
void iniciar(bool inv) { g_invertido = inv; }
void habilitar(bool a) { mundo::habilitado = a; }
void invertir(bool inv) { g_invertido = inv; }
void velocidad(float v) {
    mundo::velocidad = v;
    if (fabs(v) > mundo::velMaxima) mundo::velMaxima = fabs(v);
}
int32_t pasos() { return static_cast<int32_t>(lround(mundo::brazo * PASOS_POR_VUELTA / 360.0)); }
}  // namespace motor

#include "../firmware/furuta_sintonia/furuta_sintonia.ino"

// La tarea de control (un bucle infinito) corre en una "fibra" de Windows: así se pausa
// y se reanuda conservando sus variables locales.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

// ------------------------------------- Arnés de prueba -------------------------------------
void* g_fibraPrueba = nullptr;
void* g_fibraTarea = nullptr;
struct Dato { double t, estado, alfa, brazo, u, vel; };
struct Info { int estado = 0, falla = 0, invEnc = 0, invMot = 0; double kp = 0, ki = 0, kd = 0, fuerza = 0; } info;
std::vector<Dato> datos;
std::vector<std::string> errores;
bool latido = true;
uint32_t quedan = 0;
double uMaxima = 0.0;

void procesarSalida() {
    size_t fin;
    while ((fin = Serial.salida.find('\n')) != std::string::npos) {
        const std::string l = Serial.salida.substr(0, fin);
        Serial.salida.erase(0, fin + 1);
        Dato d;
        Info s;
        double kbp, kbv;
        unsigned long atrasos;
        if (sscanf(l.c_str(), "D,%lf,%lf,%lf,%lf,%lf,%lf", &d.t, &d.estado, &d.alfa, &d.brazo, &d.u, &d.vel) == 6) {
            datos.push_back(d);
            if (fabs(d.u) > uMaxima) uMaxima = fabs(d.u);
        } else if (sscanf(l.c_str(), "S,%d,%d,%lf,%lf,%lf,%lf,%lf,%d,%d,%lu,%lf", &s.estado, &s.falla, &s.kp, &s.ki,
                          &s.kd, &kbp, &kbv, &s.invEnc, &s.invMot, &atrasos, &s.fuerza) == 11) {
            info = s;
        } else if (l.rfind("E,", 0) == 0) {
            errores.push_back(l);
        }
    }
}

int xTaskDelayUntil(TickType_t*, TickType_t periodo) {
    while (quedan == 0) SwitchToFiber(g_fibraPrueba);
    --quedan;
    mundo::avanzar(periodo / 1000.0);
    g_millis += periodo;
    if (latido && g_millis % 100 == 0) {
        for (char c : std::string("H\n")) Serial.entrada.push_back(c);
    }
    loop();
    procesarSalida();
    return pdTRUE;
}

// Avanza la simulación el tiempo indicado
void correr(uint32_t ms) {
    quedan = ms / PERIODO_MS;
    SwitchToFiber(g_fibraTarea);
    loop();
    procesarSalida();
}

void enviar(const std::string& linea, uint32_t ms = 20) {
    for (char c : linea + "\n") Serial.entrada.push_back(c);
    loop();
    correr(ms);
}

int fallos = 0;
void comprobar(bool ok, const char* que) {
    printf("%s  %s\n", ok ? "OK   " : "FALLA", que);
    if (!ok) ++fallos;
}

void sostener(double grados) {
    mundo::sostenido = true;
    mundo::alfa = grados * mundo::PI / 180.0;
    mundo::alfad = 0.0;
}

// Reposo, brazo al centro, péndulo sostenido casi arriba, ganancias y captura
void equilibrar(const char* ganancias, double inicio = 2.0) {
    enviar("X");
    sostener(inicio);
    correr(100);
    enviar(ganancias);
    enviar("R", 300);
}

int main() {
    setup();
    g_fibraPrueba = ConvertThreadToFiber(nullptr);
    g_fibraTarea = CreateFiber(0, [](void*) { g_tarea(nullptr); }, nullptr);
    correr(200);
    comprobar(info.estado == 0 && !mundo::habilitado, "arranca en reposo con el motor apagado");
    comprobar(!datos.empty() && fabs(fabs(datos.back().alfa) - 180) < 0.2, "colgando marca 180 grados");

    // --- arranque solo cerca de la vertical ---
    enviar("G 300 0 28 3 3");
    comprobar(info.kp == 300 && info.kd == 28, "las ganancias recibidas se confirman");
    enviar("R", 500);
    comprobar(info.estado == 1 && mundo::velocidad == 0, "colgando queda armado y sin mover el brazo");
    sostener(12);
    correr(500);
    comprobar(info.estado == 1, "a 12 grados no arranca");
    sostener(2);
    correr(80);
    comprobar(info.estado == 1, "a 2 grados espera los 100 ms");
    correr(60);
    comprobar(info.estado == 2, "tras 100 ms cerca de la vertical equilibra");

    // --- equilibrio y cambio en vivo ---
    mundo::sostenido = false;
    mundo::velMaxima = 0;
    correr(10000);
    comprobar(info.estado == 2 && fabs(datos.back().alfa) < 3, "equilibra 10 s (modelo ideal)");
    comprobar(fabs(mundo::brazo) < 90, "las ganancias de brazo lo mantienen lejos del limite");
    enviar("G 350 20 30 3 3", 5000);
    comprobar(info.estado == 2 && info.kp == 350 && info.ki == 20, "cambia ganancias sin detener el lazo");
    bool continuo = true;
    for (size_t i = datos.size() - 500; i < datos.size(); ++i) continuo &= (datos[i].t - datos[i - 1].t == 5);
    comprobar(continuo, "telemetria cada 5 ms sin huecos");

    // --- perdida de comunicacion ---
    latido = false;
    correr(390);
    comprobar(info.estado == 2, "sigue activo antes de 500 ms sin mensajes");
    enviar("basura", 20);
    enviar("G 1 2", 200);
    comprobar(info.estado == 0 && info.falla == 3 && !mundo::habilitado,
              "sin comunicacion se apaga (la basura no cuenta como latido)");
    latido = true;

    // --- caida ---
    equilibrar("G 0 0 0 0 0");
    mundo::sostenido = false;
    correr(2000);
    comprobar(info.estado == 0 && info.falla == 1 && !mundo::habilitado, "al pasar de 20 grados se apaga");
    sostener(0);
    correr(500);
    comprobar(info.estado == 0, "tras caer no se rearma solo");

    // --- limite del brazo, velocidad y aceleracion ---
    mundo::velMaxima = 0;
    uMaxima = 0;
    equilibrar("G 600 0 0 0 0", 5.0);
    correr(1500);
    comprobar(info.estado == 0 && info.falla == 2, "el limite de +-270 grados del brazo apaga");
    comprobar(mundo::velMaxima <= VEL_MAX + 0.01, "la velocidad no supera 360 grados/s");
    comprobar(uMaxima <= ACEL_MAX + 0.1, "la aceleracion no supera 5000 grados/s^2");

    // --- anti-windup: pendulo sujeto a 5 grados hasta saturar la velocidad ---
    mundo::brazo = 0;
    equilibrar("G 0 2000 0 0 0", 5.0);
    correr(200);
    const double velSaturada = mundo::velocidad;
    correr(150);
    sostener(0);
    correr(100);
    comprobar(info.estado == 2 && velSaturada > 359, "la integral llega a saturar la velocidad");
    // Con el angulo en 0 queda solo la integral. Se lee restandole Kbv*velocidad = 10*360 = 3600:
    // al saturar valia unos 2700 (u = -900); sin anti-windup habria pasado de 3600 (u = 0).
    const size_t antes = datos.size();
    enviar("G 0 2000 0 0 -10");
    double primera = 0;
    for (size_t i = antes; i < datos.size() && primera == 0; ++i) primera = datos[i].u;
    printf("      velocidad al saturar: %.1f, u al leer la integral: %.0f, estado %d, falla %d\n",
           velSaturada, primera, info.estado, info.falla);
    comprobar(primera < -500 && primera > -1400, "anti-windup: la integral se congela al saturar");

    // --- PARO inmediato y ordenes rechazadas en marcha ---
    mundo::brazo = 0;
    equilibrar("G 300 0 28 3 3");
    errores.clear();
    enviar("U");
    enviar("SE 1");
    enviar("T");
    comprobar(errores.size() == 3 && info.estado == 2 && info.invEnc == 0, "en marcha rechaza calibrar/invertir/probar");
    enviar("X", 5);
    comprobar(info.estado == 0 && !mundo::habilitado && mundo::velocidad == 0, "PARO apaga en un periodo");

    // --- validacion de ganancias ---
    enviar("G 100 0 10 0 0");
    errores.clear();
    enviar("G -1 0 0 0 0");
    enviar("G nan 0 0 0 0");
    enviar("G 1 2 3 4");
    enviar("G 1 2 3 4 5 6");
    comprobar(errores.size() == 4 && info.kp == 100, "rechaza ganancias negativas, NaN o incompletas");

    // --- prueba de motor ---
    sostener(180);
    mundo::brazo = 0;
    enviar("T", 2000);
    comprobar(info.estado == 3 && fabs(mundo::brazo - 30) < 1.5, "prueba de motor: avanza +30 grados");
    correr(3000);
    comprobar(info.estado == 0 && fabs(mundo::brazo) < 1.5 && !mundo::habilitado, "prueba de motor: regresa y apaga");

    // --- swing-up ---
    sostener(180);
    correr(100);
    enviar("Z", 100);
    enviar("G 0 0 0 0 0");
    errores.clear();
    enviar("L", 100);
    comprobar(info.estado == 0 && errores.size() == 1, "swing-up sin ganancias del PID se rechaza");
    enviar("G 282 0 25 4 4");
    errores.clear();
    enviar("F 6000");
    enviar("F -1");
    enviar("F nan");
    comprobar(errores.size() == 3, "rechaza fuerzas fuera de 0 a 5000");
    enviar("F 4000", 40);
    comprobar(info.fuerza == 4000, "la fuerza se confirma en el estado");

    mundo::brazo = 0;
    mundo::velMaxima = 0;
    uMaxima = 0;
    enviar("L", 20);
    mundo::sostenido = false;
    comprobar(info.estado == 4 && mundo::habilitado, "swing-up arranca desde abajo");
    double brazoMaximo = 0;
    uint32_t captura = 0;
    for (uint32_t t = 0; t < 20000; t += 20) {
        correr(20);
        if (fabs(mundo::brazo) > brazoMaximo) brazoMaximo = fabs(mundo::brazo);
        if (!captura && info.estado == 2) captura = t;
    }
    printf("      capturo a los %.2f s, brazo maximo %.0f, final alfa %.2f brazo %.1f, estado %d falla %d\n",
           captura / 1000.0, brazoMaximo, datos.back().alfa, mundo::brazo, info.estado, info.falla);
    comprobar(captura > 0 && info.estado == 2, "swing-up: levanta, captura y sigue equilibrando");
    comprobar(fabs(datos.back().alfa) < 3 && fabs(mundo::brazo) < 30, "tras capturar queda arriba y centrado");
    comprobar(brazoMaximo < LIMITE_BRAZO, "el brazo no llega al limite");
    comprobar(mundo::velMaxima <= VEL_MAX + 0.01 && uMaxima <= ACEL_MAX + 0.1, "swing-up respeta velocidad y aceleracion");

    enviar("X");
    sostener(180);
    correr(100);
    mundo::brazo = 0;
    enviar("L", 20);
    mundo::sostenido = false;
    correr(300);
    enviar("X", 5);
    comprobar(info.estado == 0 && !mundo::habilitado, "PARO corta el swing-up");

    sostener(180);
    correr(100);
    mundo::brazo = 0;
    enviar("L", 20);
    latido = false;
    correr(700);
    comprobar(info.estado == 0 && info.falla == 3 && !mundo::habilitado, "swing-up se apaga sin comunicacion");
    latido = true;

    sostener(180);
    correr(100);
    mundo::brazo = 0;
    enviar("F 0");
    enviar("L", 19000);
    comprobar(info.estado == 4, "sin empuje sigue intentando antes de 20 s");
    correr(2000);
    comprobar(info.estado == 0 && info.falla == 4 && !mundo::habilitado, "swing-up sin capturar se apaga a los 20 s");
    enviar("F 4000");

    // --- calibracion y signos ---
    sostener(10);
    correr(100);
    enviar("SE 1", 100);
    comprobar(info.invEnc == 1 && fabs(datos.back().alfa + 10) < 0.2, "invertir encoder cambia el signo");
    sostener(180);
    correr(100);
    comprobar(fabs(fabs(datos.back().alfa) - 180) < 0.2, "al invertir se conserva la referencia colgando");
    enviar("SM 1", 100);
    comprobar(info.invMot == 1 && motor::g_invertido && g_memoria["invEnc"] && g_memoria["invMot"],
              "los signos se aplican y se guardan");
    sostener(7);
    correr(100);
    enviar("U", 100);
    comprobar(fabs(datos.back().alfa) < 0.1, "'vertical aqui' pone el angulo en 0");
    sostener(187);
    correr(100);
    enviar("Z", 100);
    comprobar(fabs(fabs(datos.back().alfa) - 180) < 0.1, "'colgando aqui' pone el angulo en 180");

    printf("\n%s (%d fallos)\n", fallos ? "HAY FALLOS" : "TODO CORRECTO", fallos);
    return fallos ? 1 : 0;
}
