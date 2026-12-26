#include "nucleo.h"

#include <math.h>

#include "config.h"

namespace nucleo {

namespace {

constexpr float GRADOS_POR_CUENTA = 360.0f / CUENTAS_POR_VUELTA;
constexpr float GRADOS_POR_PASO = 360.0f / PASOS_POR_VUELTA;
constexpr float RADIANES = 3.14159265f / 180.0f;
constexpr float GANANCIA_MAXIMA = 100000.0f;   // descarta valores corruptos

float saturar(float v, float limite) { return v > limite ? limite : (v < -limite ? -limite : v); }

bool valida(float g) { return isfinite(g) && fabsf(g) <= GANANCIA_MAXIMA; }

}  // namespace

float envolver(float grados) {
    float a = fmodf(grados + 180.0f, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a - 180.0f;
}

void Nucleo::iniciar(int32_t cuentas, int32_t pasos, bool encoderInvertido, bool motorInvertido) {
    cuentas_ = cuentas;
    pasos_ = pasos;
    pasosCero_ = pasos;
    invEnc_ = encoderInvertido;
    invMot_ = motorInvertido;
    apagar(NINGUNA);
    colgandoAqui();
}

float Nucleo::angulo() const {
    const int32_t c = invEnc_ ? -cuentas_ : cuentas_;
    // La resta se reduce a una vuelta antes de pasar a float para no perder precisión
    return envolver(((c - cuentasArriba_) % CUENTAS_POR_VUELTA) * GRADOS_POR_CUENTA);
}

void Nucleo::reiniciarControl() {
    terminoI_ = 0.0f;
    velocidad_ = 0.0f;
    ticksCaptura_ = 0;
    ticksPrueba_ = 0;
    ticksLevantar_ = 0;
    refBrazo_ = 0.0f;
    calmando_ = false;
    ticksCalma_ = 0;
    ticksBombeo_ = 0;
}

void Nucleo::apagar(Falla falla) {
    estado_ = ESPERA;
    falla_ = falla;
    reiniciarControl();
}

bool Nucleo::armar() {
    if (estado_ != ESPERA) return false;
    reiniciarControl();
    recuperaciones_ = 0;
    pasosCero_ = pasos_;          // el brazo, donde esté ahora, es el centro
    falla_ = NINGUNA;
    estado_ = ARMADO;
    return true;
}

bool Nucleo::levantar() {
    if (estado_ != ESPERA || g_.kp <= 0.0f) return false;
    reiniciarControl();
    recuperaciones_ = 0;
    pasosCero_ = pasos_;          // el brazo, donde esté ahora, es el centro
    falla_ = NINGUNA;
    estado_ = LEVANTANDO;
    return true;
}

bool Nucleo::ponerFuerza(float fuerza) {
    if (!isfinite(fuerza) || fuerza < 0.0f || fuerza > ACEL_MAX) return false;
    fuerza_ = fuerza;
    return true;
}

void Nucleo::ponerRecuperar(bool activo) { recuperar_ = activo; }

void Nucleo::volverALevantar() {
    // Se cayó equilibrando: swing-up desde donde está. No se toca la velocidad (el motor sigue
    // girando sin saltos) ni el centro del brazo (el cable no se va torciendo).
    terminoI_ = 0.0f;
    ticksLevantar_ = 0;
    calmando_ = true;           // primero calmarlo abajo; luego subirlo como desde el reposo
    ticksCalma_ = 0;
    ticksBombeo_ = 0;
    ++recuperaciones_;
    falla_ = NINGUNA;
    estado_ = LEVANTANDO;
}

bool Nucleo::ponerEnergia(float a) {
    if (estado_ != ESPERA || !isfinite(a) || a < ENERGIA_A_MIN || a > ENERGIA_A_MAX) return false;
    energia_ = a;
    return true;
}

bool Nucleo::medirPeriodo() {
    if (estado_ != ESPERA) return false;
    reiniciarControl();
    ticksMedir_ = 0;
    betaPrevia_ = 0.0f;
    ultimoCero_ = 0.0f;
    primerCruce_ = 0.0f;
    pico_ = 0.0f;
    sumaPicos_ = 0.0f;
    lado_ = 0;
    cruces_ = 0;
    falla_ = NINGUNA;
    estado_ = MIDIENDO;     // motor encendido a velocidad 0: el brazo queda fijo
    return true;
}

void Nucleo::medirPaso(float alfa) {
    ++ticksMedir_;
    const float t = ticksMedir_ * TS;
    const float beta = envolver(alfa - 180.0f);   // 0 = colgando

    // Instante del cruce por 0, interpolado entre las dos muestras
    if (ticksMedir_ > 1 && fabsf(beta) < 90.0f && fabsf(betaPrevia_) < 90.0f
        && ((beta >= 0.0f) != (betaPrevia_ >= 0.0f))) {
        const float d = fabsf(betaPrevia_) + fabsf(beta);
        ultimoCero_ = t - TS + (d > 0.0f ? TS * fabsf(betaPrevia_) / d : 0.0f);
    }
    betaPrevia_ = beta;
    if (fabsf(beta) > pico_) pico_ = fabsf(beta);

    const int lado = (beta > MEDIR_HISTERESIS) ? 1 : (beta < -MEDIR_HISTERESIS) ? -1 : lado_;
    if (lado == lado_) return;
    const bool medioCiclo = (lado_ != 0);
    lado_ = lado;
    if (!medioCiclo) {
        pico_ = 0.0f;
        return;
    }
    // Terminó un medio ciclo: su amplitud fue pico_
    const float pico = pico_;
    pico_ = 0.0f;
    if (pico > MEDIR_AMPLITUD_MAX || pico < MEDIR_AMPLITUD_MIN) {
        cruces_ = 0;                // oscila demasiado o casi nada: volver a empezar
        sumaPicos_ = 0.0f;
        return;
    }
    if (cruces_ == 0) {
        primerCruce_ = ultimoCero_;
    } else {
        sumaPicos_ += pico;
    }
    ++cruces_;
    if (cruces_ < 2 * MEDIR_PERIODOS + 1) return;

    // Periodos completos (de un cruce al mismo cruce dos medios ciclos después): no les afecta
    // que "colgando aquí" esté un poco corrido
    const float periodo = (ultimoCero_ - primerCruce_) / MEDIR_PERIODOS;
    const float th = (sumaPicos_ / (2 * MEDIR_PERIODOS)) * RADIANES;
    const float periodo0 = periodo / (1.0f + th * th / 16.0f + 11.0f * th * th * th * th / 3072.0f);
    const float w0 = 2.0f * 3.14159265f / periodo0;
    const float a = w0 * w0;
    if (periodo > 0.0f && a >= ENERGIA_A_MIN && a <= ENERGIA_A_MAX) {
        energia_ = a;
        apagar(NINGUNA);
    } else {
        apagar(SIN_MEDICION);
    }
}

void Nucleo::paro() { apagar(NINGUNA); }

bool Nucleo::probarMotor() {
    if (estado_ != ESPERA) return false;
    reiniciarControl();
    pasosCero_ = pasos_;
    falla_ = NINGUNA;
    estado_ = PRUEBA;
    return true;
}

bool Nucleo::verticalAqui() {
    if (estado_ != ESPERA) return false;
    cuentasArriba_ = invEnc_ ? -cuentas_ : cuentas_;
    alfaPrevio_ = angulo();
    derivada_ = 0.0f;
    return true;
}

bool Nucleo::colgandoAqui() {
    if (estado_ != ESPERA) return false;
    cuentasArriba_ = (invEnc_ ? -cuentas_ : cuentas_) + CUENTAS_POR_VUELTA / 2;
    alfaPrevio_ = angulo();
    derivada_ = 0.0f;
    return true;
}

bool Nucleo::invertirEncoder(bool invertido) {
    if (estado_ != ESPERA) return false;
    if (invertido != invEnc_) {
        invEnc_ = invertido;
        cuentasArriba_ = -cuentasArriba_;   // conserva la referencia física: solo cambia el signo
        alfaPrevio_ = angulo();
        derivada_ = 0.0f;
    }
    return true;
}

bool Nucleo::invertirMotor(bool invertido) {
    if (estado_ != ESPERA) return false;
    invMot_ = invertido;
    return true;
}

bool Nucleo::ponerGanancias(const Ganancias& g) {
    if (!valida(g.kp) || !valida(g.ki) || !valida(g.kd) || !valida(g.kbp) || !valida(g.kbv)) return false;
    if (g.kp < 0.0f || g.ki < 0.0f || g.kd < 0.0f) return false;   // el signo se corrige invirtiendo
    g_ = g;
    if (g_.ki == 0.0f) terminoI_ = 0.0f;
    return true;
}

float Nucleo::limitarU(float u) const {
    u = saturar(u, ACEL_MAX);
    const float maxima = (VEL_MAX - velocidad_) / TS;    // no pasar de +VEL_MAX
    const float minima = (-VEL_MAX - velocidad_) / TS;   // ni de -VEL_MAX
    if (u > maxima) u = maxima;
    if (u < minima) u = minima;
    return u;
}

float Nucleo::calcularPID(float alfa, float brazo) {
    const float sinI = g_.kp * alfa + g_.kd * derivada_ + g_.kbp * (brazo - refBrazo_)
                     + g_.kbv * velocidad_;

    // La integral se acumula ya multiplicada por Ki: cambiar Ki en vivo no produce saltos.
    float candidato = (g_.ki == 0.0f) ? 0.0f : saturar(terminoI_ + g_.ki * alfa * TS, ACEL_MAX);
    const float pedida = sinI + candidato;
    float u = limitarU(pedida);

    // Anti-windup: si está saturado y la integral empuja más hacia la saturación, no acumular.
    if (u != pedida && (candidato - terminoI_) * (pedida - u) > 0.0f) {
        candidato = terminoI_;
        u = limitarU(sinI + candidato);
    }
    terminoI_ = candidato;
    return u;
}

bool Nucleo::puedeCapturar(float alfa) const {
    return fabsf(alfa) < LEVANTAR_CAPTURA_ANGULO && fabsf(derivada_) < LEVANTAR_CAPTURA_VELOCIDAD
        && fabsf(alfa + LEVANTAR_PREDICCION_S * derivada_) < LEVANTAR_PREDICCION_MAX;
}

float Nucleo::energiaPendulo(float alfa) const {
    // Energía normalizada del péndulo: 0 = quieto arriba, -2 = quieto abajo
    const float w = derivada_ * RADIANES;
    return w * w / (2.0f * energia_) + cosf(alfa * RADIANES) - 1.0f;
}

float Nucleo::calcularLevantar(float alfa, float brazo, float objetivo) const {
    const float rad = alfa * RADIANES;
    const float w = derivada_ * RADIANES;
    // Acelerar contra (velocidad·cos alfa) mete energía; con exceso de energía se invierte
    const float sentido = (w * cosf(rad) >= 0.0f) ? 1.0f : -1.0f;
    const float falta = saturar(LEVANTAR_KE * (objetivo - energiaPendulo(alfa)), 1.0f);
    return -fuerza_ * falta * sentido - LEVANTAR_BRAZO_POS * brazo - LEVANTAR_BRAZO_VEL * velocidad_;
}

Salida Nucleo::paso(int32_t cuentas, int32_t pasos, uint32_t msSinRx) {
    cuentas_ = cuentas;
    pasos_ = pasos;

    // --- Medición ---
    const float alfa = angulo();
    const float cruda = envolver(alfa - alfaPrevio_) / TS;
    alfaPrevio_ = alfa;
    derivada_ += (TS / (TAU_DERIVADA_S + TS)) * (cruda - derivada_);
    const float brazo = (pasos_ - pasosCero_) * GRADOS_POR_PASO;

    // --- Seguridad (antes de calcular el control) ---
    if (estado_ != ESPERA) {
        if (msSinRx > TIEMPO_SIN_COMUNICACION_MS) {
            apagar(SIN_COMUNICACION);
        } else if (fabsf(brazo) > LIMITE_BRAZO) {
            apagar(LIMITE_DEL_BRAZO);
        } else if (estado_ == ACTIVO && fabsf(alfa) > ANGULO_CAIDA) {
            if (recuperar_ && g_.kp > 0.0f) {
                volverALevantar();
            } else {
                apagar(CAIDA);
            }
        } else if (estado_ == LEVANTANDO && ticksLevantar_ * TS >= LEVANTAR_TIEMPO_MAX_S) {
            apagar(SIN_CAPTURA);
        } else if (estado_ == MIDIENDO && ticksMedir_ * TS >= MEDIR_TIEMPO_MAX_S) {
            apagar(SIN_MEDICION);
        }
    }

    // --- Control ---
    float u = 0.0f;
    if (estado_ == ARMADO) {
        const bool cerca = fabsf(alfa) < CAPTURA_ANGULO && fabsf(derivada_) < CAPTURA_VELOCIDAD;
        ticksCaptura_ = cerca ? ticksCaptura_ + 1 : 0;
        if (ticksCaptura_ >= CAPTURA_MS / PERIODO_MS) {
            terminoI_ = 0.0f;
            estado_ = ACTIVO;
        }
    }
    if (estado_ == LEVANTANDO) {
        ++ticksLevantar_;
        if (calmando_) {
            if (energiaPendulo(alfa) < CALMA_ENERGIA || ++ticksCalma_ * TS >= CALMA_TIEMPO_MAX_S) {
                calmando_ = false;
                ticksBombeo_ = 0;
            }
        } else if (++ticksBombeo_ * TS >= LEVANTAR_RECALMAR_S) {
            calmando_ = true;       // da vueltas sin poder atraparlo: calmarlo y volver a empezar
            ticksCalma_ = 0;
        }
        if (!calmando_ && puedeCapturar(alfa)) {
            terminoI_ = 0.0f;
            refBrazo_ = (LEVANTAR_REGRESO_BRAZO > 0.0f) ? brazo : 0.0f;
            estado_ = ACTIVO;
        } else {
            u = limitarU(calcularLevantar(alfa, brazo, calmando_ ? CALMA_ENERGIA : LEVANTAR_ENERGIA_OBJ));
        }
    }
    if (estado_ == MIDIENDO) {
        medirPaso(alfa);    // u = 0 y velocidad 0: el brazo se queda quieto
    }
    if (estado_ == ACTIVO) {
        refBrazo_ -= saturar(refBrazo_, LEVANTAR_REGRESO_BRAZO * TS);
        u = calcularPID(alfa, brazo);
    } else if (estado_ == PRUEBA) {
        const float t = ticksPrueba_++ * TS;
        const float objetivo = (t < 1.0f) ? PRUEBA_VELOCIDAD
                             : (t < 3.0f) ? 0.0f
                             : (t < 4.0f) ? -PRUEBA_VELOCIDAD : 0.0f;
        if (t >= 4.5f) {
            apagar(NINGUNA);
        } else {
            u = limitarU((objetivo - velocidad_) / TS);
        }
    }

    if (estado_ == ACTIVO || estado_ == PRUEBA || estado_ == LEVANTANDO) {
        velocidad_ = saturar(velocidad_ + u * TS, VEL_MAX);
    } else {
        velocidad_ = 0.0f;
    }

    Salida s;
    s.habilitar = (estado_ != ESPERA);
    s.velocidad = velocidad_;
    s.u = u;
    s.alfa = alfa;
    s.brazo = brazo;
    return s;
}

}  // namespace nucleo
