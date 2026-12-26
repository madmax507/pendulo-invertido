// Lógica de control y seguridad. No depende de Arduino, así se puede probar en la PC.
//
// Ángulos en grados. alfa = péndulo (0 = arriba), brazo = posición del brazo (0 = donde
// estaba al pulsar Iniciar). La salida u es la ACELERACIÓN del brazo [°/s²]:
//   u = Kp·alfa + Ki·∫alfa + Kd·d(alfa)/dt + Kbp·brazo + Kbv·velocidad_brazo
// y se integra a velocidad. Todas las ganancias de brazo son positivas para centrar
// (mismo signo que el LQR de un péndulo invertido), aunque se admite cualquier signo.
#pragma once

#include <stdint.h>

#include "config.h"

namespace nucleo {

struct Ganancias {
    float kp = 0.0f;    // [1/s²]
    float ki = 0.0f;    // [1/s³]
    float kd = 0.0f;    // [1/s]
    float kbp = 0.0f;   // posición del brazo [1/s²]
    float kbv = 0.0f;   // velocidad del brazo [1/s]
};

enum Estado : uint8_t { ESPERA = 0, ARMADO = 1, ACTIVO = 2, PRUEBA = 3, LEVANTANDO = 4, MIDIENDO = 5 };
enum Falla : uint8_t { NINGUNA = 0, CAIDA = 1, LIMITE_DEL_BRAZO = 2, SIN_COMUNICACION = 3, SIN_CAPTURA = 4,
                       SIN_MEDICION = 5 };

struct Salida {
    bool habilitar = false;   // driver encendido
    float velocidad = 0.0f;   // velocidad comandada del brazo [°/s]
    float u = 0.0f;           // aceleración comandada [°/s²]
    float alfa = 0.0f;        // [°]
    float brazo = 0.0f;       // [°]
};

class Nucleo {
public:
    // Fija la referencia suponiendo el péndulo COLGANDO quieto (arriba = media vuelta).
    void iniciar(int32_t cuentas, int32_t pasos, bool encoderInvertido, bool motorInvertido);

    // Un periodo de control. msSinRx = tiempo desde el último mensaje válido de la PC.
    Salida paso(int32_t cuentas, int32_t pasos, uint32_t msSinRx);

    // Órdenes. Devuelven false si no se permiten en el estado actual.
    bool armar();                       // esperar a que el péndulo esté cerca de la vertical
    bool levantar();                    // swing-up desde abajo y, al llegar arriba, PID (pide Kp > 0)
    bool ponerFuerza(float fuerza);     // empuje del swing-up [°/s²], de 0 a ACEL_MAX
    bool ponerEnergia(float a);         // g / longitud equivalente del swing-up (solo en reposo)
    bool medirPeriodo();                // brazo quieto; mide el periodo colgando y fija la energía
    void ponerRecuperar(bool activo);   // si se cae equilibrando, volver al swing-up en vez de apagar
    void paro();                        // apagar siempre
    bool probarMotor();                 // +30°, pausa y regreso
    bool verticalAqui();                // la posición actual es 0° (arriba)
    bool colgandoAqui();                // la posición actual es 180° (abajo)
    bool invertirEncoder(bool invertido);
    bool invertirMotor(bool invertido);
    bool ponerGanancias(const Ganancias& g);   // se admite en cualquier estado

    Estado estado() const { return estado_; }
    Falla falla() const { return falla_; }
    const Ganancias& ganancias() const { return g_; }
    bool encoderInvertido() const { return invEnc_; }
    bool motorInvertido() const { return invMot_; }
    float fuerza() const { return fuerza_; }
    float energia() const { return energia_; }
    bool recuperar() const { return recuperar_; }
    uint32_t recuperaciones() const { return recuperaciones_; }

private:
    float angulo() const;               // alfa envuelto a [-180, 180)
    void apagar(Falla falla);
    void reiniciarControl();
    float limitarU(float u) const;      // limita aceleración y velocidad
    float calcularPID(float alfa, float brazo);
    bool puedeCapturar(float alfa) const;
    float energiaPendulo(float alfa) const;   // 0 = quieto arriba, -2 = quieto abajo
    float calcularLevantar(float alfa, float brazo, float objetivo) const;
    void medirPaso(float alfa);
    void volverALevantar();

    Ganancias g_;
    Estado estado_ = ESPERA;
    Falla falla_ = NINGUNA;
    bool invEnc_ = false;
    bool invMot_ = false;
    int32_t cuentas_ = 0;      // última lectura cruda del encoder
    int32_t pasos_ = 0;        // última lectura del contador de pasos
    int32_t cuentasArriba_ = 0;
    int32_t pasosCero_ = 0;
    float alfaPrevio_ = 0.0f;
    float derivada_ = 0.0f;    // derivada filtrada de alfa [°/s]
    float terminoI_ = 0.0f;    // aporte integral en [°/s²]
    float velocidad_ = 0.0f;   // [°/s]
    uint32_t ticksCaptura_ = 0;
    uint32_t ticksPrueba_ = 0;
    uint32_t ticksLevantar_ = 0;
    float refBrazo_ = 0.0f;    // centro del brazo que usa el PID [°]; vuelve a 0 tras capturar
    float fuerza_ = LEVANTAR_FUERZA_INICIAL;
    float energia_ = ENERGIA_A;
    bool recuperar_ = false;
    bool calmando_ = false;     // swing-up quitando energía (ver CALMA_ENERGIA)
    uint32_t ticksCalma_ = 0;
    uint32_t ticksBombeo_ = 0;  // tiempo bombeando energía desde la última calma
    uint32_t recuperaciones_ = 0;   // caídas recuperadas desde el último INICIAR / SWING-UP

    // Medición del periodo (ángulos medidos desde la posición colgando)
    uint32_t ticksMedir_ = 0;
    float betaPrevia_ = 0.0f;
    float ultimoCero_ = 0.0f;  // instante del último cruce por la posición colgando [s]
    float primerCruce_ = 0.0f;
    float pico_ = 0.0f;        // amplitud del medio ciclo actual [°]
    float sumaPicos_ = 0.0f;
    int lado_ = 0;             // -1 / +1 con histéresis; 0 = todavía no se sabe
    int cruces_ = 0;
};

float envolver(float grados);           // a [-180, 180)

}  // namespace nucleo
