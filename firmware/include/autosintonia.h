// Auto-sintonía del PID mientras el péndulo está balanceando (búsqueda "twiddle" / descenso por
// coordenadas). No depende de Arduino: se puede probar en el PC (pruebas/host_autosintonia.cpp).
//
// Idea: partiendo de las ganancias actuales, prueba subir y bajar Kp, Ki y Kd de a una. Cada prueba
// dura T_ASENTAR + T_MEDIR segundos y se califica con J = promedio(α²) + W_ALFAD·promedio(α̇²)
// (menor = péndulo más quieto). Si la prueba mejora J se queda con esas ganancias y agranda el paso;
// si no, vuelve atrás y achica el paso. Termina cuando los pasos son pequeños o tras RONDAS_MAX.
//
// Seguridad: si durante una prueba |α| supera ALFA_ABORTO, esa prueba se descarta en el acto y se
// vuelven a poner las mejores ganancias conocidas (antes de que salte el corte de 20° del firmware).
// Las ganancias nunca salen del rango [MIN_REL, MAX_REL] × ganancias iniciales.
#pragma once

#include <stdint.h>

namespace autosint {

enum class Fase : uint8_t { INACTIVO, PROBANDO, TERMINADO, ABORTADO };

constexpr float T_ASENTAR = 0.5f;       // s que se ignoran tras cambiar las ganancias
constexpr float T_MEDIR = 2.0f;         // s que se mide J en cada prueba
constexpr float W_ALFAD = 0.02f;        // peso de α̇² en J
constexpr float PASO_INICIAL = 0.20f;   // paso inicial relativo (20 % de cada ganancia)
constexpr float PASO_FINAL = 0.03f;     // termina cuando todos los pasos bajan del 3 %
constexpr int RONDAS_MAX = 8;
constexpr float MIN_REL = 0.4f;         // límites de las ganancias respecto a las iniciales
constexpr float MAX_REL = 2.5f;
constexpr float ALFA_ABORTO = 0.21f;    // ≈ 12°: descarta la prueba antes de llegar al corte de 20°
constexpr float T_RECUPERAR = 1.0f;     // s con las mejores ganancias tras descartar una prueba

class Sintonizador {
public:
    // ts = periodo del lazo [s]; kp/ki/kd = ganancias de partida
    void iniciar(float ts, float kp, float ki, float kd);

    // Llamar en cada tick mientras se balancea con PID. Devuelve en g[3] las ganancias a usar.
    void paso(float alfa, float alfad, float g[3]);

    // El péndulo se cayó o el usuario lo detuvo: deja en g[3] las mejores ganancias encontradas.
    void abortar(const char* motivo, float g[3]);

    bool activo() const { return fase_ == Fase::PROBANDO; }
    Fase fase() const { return fase_; }
    int ronda() const { return ronda_; }
    int pruebas() const { return pruebas_; }
    float jInicial() const { return jInicial_; }
    float jMejor() const { return jMejor_; }
    const float* mejores() const { return mejor_; }
    const char* mensaje() const { return mensaje_; }

private:
    enum class Etapa : uint8_t { BASE, SUBIR, BAJAR };

    void empezarPrueba(float g[3]);
    void terminarPrueba(float j, float g[3]);
    void siguienteParametro(float g[3]);
    float acotar(int i, float v) const;

    Fase fase_ = Fase::INACTIVO;
    Etapa etapa_ = Etapa::BASE;
    float ts_ = 0.005f;
    float inicial_[3] = {0, 0, 0};
    float mejor_[3] = {0, 0, 0};
    float prueba_[3] = {0, 0, 0};
    float dp_[3] = {0, 0, 0};
    int i_ = 0;                  // parámetro que se está moviendo (0 = Kp, 1 = Ki, 2 = Kd)
    int ronda_ = 0;
    int pruebas_ = 0;
    uint32_t tick_ = 0;          // ticks desde que empezó la prueba actual
    uint32_t recuperar_ = 0;     // ticks que faltan de recuperación con las mejores ganancias
    double suma_ = 0.0;          // acumulado de J en la ventana de medición
    uint32_t n_ = 0;
    float jInicial_ = 0.0f;
    float jMejor_ = 0.0f;
    const char* mensaje_ = "inactivo";
};

}  // namespace autosint
