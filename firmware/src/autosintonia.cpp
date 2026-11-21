#include "autosintonia.h"

#include <math.h>

namespace autosint {

void Sintonizador::iniciar(float ts, float kp, float ki, float kd) {
    ts_ = ts;
    const float g0[3] = {kp, ki, kd};
    for (int i = 0; i < 3; ++i) {
        inicial_[i] = g0[i];
        mejor_[i] = g0[i];
        prueba_[i] = g0[i];
        dp_[i] = PASO_INICIAL * g0[i];
    }
    i_ = 0;
    ronda_ = 0;
    pruebas_ = 0;
    recuperar_ = 0;
    jInicial_ = jMejor_ = 0.0f;
    etapa_ = Etapa::BASE;           // primero se mide J con las ganancias de partida
    fase_ = Fase::PROBANDO;
    mensaje_ = "midiendo las ganancias actuales";
    tick_ = 0;
    suma_ = 0.0;
    n_ = 0;
}

float Sintonizador::acotar(int i, float v) const {
    const float lo = MIN_REL * inicial_[i];
    const float hi = MAX_REL * inicial_[i];
    return v < lo ? lo : (v > hi ? hi : v);
}

void Sintonizador::empezarPrueba(float g[3]) {
    for (int k = 0; k < 3; ++k) g[k] = (recuperar_ > 0) ? mejor_[k] : prueba_[k];
    tick_ = 0;
    suma_ = 0.0;
    n_ = 0;
}

void Sintonizador::paso(float alfa, float alfad, float g[3]) {
    if (fase_ != Fase::PROBANDO) return;

    if (recuperar_ > 0) {                     // tras una prueba descartada: estabilizar con las mejores
        --recuperar_;
        for (int k = 0; k < 3; ++k) g[k] = mejor_[k];
        if (recuperar_ == 0) empezarPrueba(g);
        return;
    }
    if (fabsf(alfa) > ALFA_ABORTO) {          // demasiado inclinado: esta prueba es mala, volver atrás
        terminarPrueba(INFINITY, g);
        return;
    }
    for (int k = 0; k < 3; ++k) g[k] = prueba_[k];

    ++tick_;
    const uint32_t nAsentar = static_cast<uint32_t>(T_ASENTAR / ts_);
    const uint32_t nMedir = static_cast<uint32_t>(T_MEDIR / ts_);
    if (tick_ <= nAsentar) return;
    suma_ += static_cast<double>(alfa) * alfa + W_ALFAD * static_cast<double>(alfad) * alfad;
    ++n_;
    if (n_ >= nMedir) terminarPrueba(static_cast<float>(suma_ / n_), g);
}

void Sintonizador::terminarPrueba(float j, float g[3]) {
    ++pruebas_;
    const bool mejora = j < jMejor_;
    if (!isfinite(j)) recuperar_ = static_cast<uint32_t>(T_RECUPERAR / ts_);

    switch (etapa_) {
        case Etapa::BASE:
            if (!isfinite(j)) {               // ni las ganancias de partida aguantan: no hay de dónde partir
                abortar("el péndulo se inclina demasiado con las ganancias actuales", g);
                return;
            }
            jInicial_ = jMejor_ = j;
            etapa_ = Etapa::SUBIR;
            prueba_[i_] = acotar(i_, mejor_[i_] + dp_[i_]);
            break;

        case Etapa::SUBIR:
            if (mejora) {
                jMejor_ = j;
                for (int k = 0; k < 3; ++k) mejor_[k] = prueba_[k];
                dp_[i_] *= 1.2f;
                siguienteParametro(g);
                return;
            }
            etapa_ = Etapa::BAJAR;
            for (int k = 0; k < 3; ++k) prueba_[k] = mejor_[k];
            prueba_[i_] = acotar(i_, mejor_[i_] - dp_[i_]);
            break;

        case Etapa::BAJAR:
            if (mejora) {
                jMejor_ = j;
                for (int k = 0; k < 3; ++k) mejor_[k] = prueba_[k];
                dp_[i_] *= 1.2f;
            } else {
                dp_[i_] *= 0.6f;              // ni subir ni bajar mejora: buscar más cerca
            }
            siguienteParametro(g);
            return;
    }
    mensaje_ = "probando";
    empezarPrueba(g);
}

void Sintonizador::siguienteParametro(float g[3]) {
    for (int k = 0; k < 3; ++k) prueba_[k] = mejor_[k];
    if (++i_ == 3) {
        i_ = 0;
        ++ronda_;
        bool pasosChicos = true;
        for (int k = 0; k < 3; ++k) {
            if (dp_[k] > PASO_FINAL * inicial_[k]) pasosChicos = false;
        }
        if (pasosChicos || ronda_ >= RONDAS_MAX) {
            for (int k = 0; k < 3; ++k) g[k] = mejor_[k];
            recuperar_ = 0;
            fase_ = Fase::TERMINADO;
            mensaje_ = "terminado: se aplicaron las mejores ganancias";
            return;
        }
    }
    etapa_ = Etapa::SUBIR;
    prueba_[i_] = acotar(i_, mejor_[i_] + dp_[i_]);
    mensaje_ = "probando";
    empezarPrueba(g);
}

void Sintonizador::abortar(const char* motivo, float g[3]) {
    for (int k = 0; k < 3; ++k) g[k] = mejor_[k];
    if (fase_ == Fase::PROBANDO) {
        fase_ = Fase::ABORTADO;
        mensaje_ = motivo;
    }
}

}  // namespace autosint
