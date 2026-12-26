/**
 * pendulo-esp32.ino
 *
 * Puente entre Python y el péndulo invertido, para ESP32.
 * Adaptación de pendulum-controller.ino (ShawnHymel/pendulum-pid, licencia 0BSD)
 * con el MISMO protocolo serie, así que control_comms.py y pendulo_pid.py
 * funcionan sin cambios.
 *
 * Hardware supuesto:
 *   - ESP32 clásico (DevKit con chip USB CP2102 o CH340)
 *   - Motor paso a paso con driver STEP/DIR (A4988, DRV8825, TMC2208...)
 *   - Encoder incremental de cuadratura (canales A y B) en el eje del péndulo
 *
 * Librerías (Gestor de librerías del Arduino IDE):
 *   - FastAccelStepper (de gin66): genera los pasos por hardware
 *   - ArduinoJson versión 6.x (NO la 7)
 */

#include <FastAccelStepper.h>
#include "control-comms.hpp"

// Necesario si el compilador usa C++11 (núcleo ESP32 2.x); inofensivo en C++17
constexpr char ControlComms::rx_action_key[];
constexpr char ControlComms::rx_command_key[];

/******************************************************************************
 * AJUSTA ESTO A TU MONTAJE
 */

// Pines. Evita 0, 2, 5, 12, 15 (arranque) y 6-11 (flash).
// 34-39 solo son entradas y NO tienen pull-up interno.
const int ENC_A_PIN = 32;
const int ENC_B_PIN = 33;
const int STP_STEP_PIN = 25;   // mismos pines que furuta_pid / pendulo_invertido
const int STP_DIR_PIN = 26;
const int STP_EN_PIN = 27;   // pon -1 si tu driver no usa el pin ENABLE

// Encoder: pulsos por vuelta (PPR) del datasheet x 4 (se cuentan los 4 flancos).
// Ejemplo: encoder de 600 PPR -> 2400.
const int ENC_COUNTS_PER_REV = 4000;   // C38S6G5-1000Z: 1000 PPR x 4

// Motor: 200 pasos por vuelta (1.8°) x micropasos puestos con los jumpers
// MS1/MS2/MS3 del driver. El original usa 1/8.
const int STP_STEPS_PER_REV = 200;
const int MICROSTEPS = 16;             // A4988 con MS1, MS2 y MS3 a 3V3

// Velocidad y aceleración en micropasos/s y micropasos/s^2.
// Equivalen a los valores del kit de ST; súbelos si el brazo reacciona lento.
const uint32_t STP_MAX_SPEED_HZ = 15000; // antes 5000: el brazo reaccionaba muy lento
const int32_t STP_ACCEL = 80000;         // antes 10000: tardaba ~0.5 s en acelerar

/******************************************************************************
 * Protocolo (igual que el original, no cambiar)
 */

static const unsigned long BAUD_RATE = 500000;
static const ControlComms::DebugLevel CTRL_DEBUG = ControlComms::DEBUG_ERROR;
static constexpr size_t NUM_ACTIONS = 1;
static constexpr size_t NUM_OBS = 2;
static const int STATUS_OK = 0;
static const int STATUS_STP_MOVING = 1;
static const int CMD_SET_HOME = 0;
static const int CMD_MOVE_TO = 1;
static const int CMD_MOVE_BY = 2;
static const int CMD_SET_STEP_MODE = 3;

/******************************************************************************
 * Globales
 */

const long STP_USTEPS_PER_REV = (long)STP_STEPS_PER_REV * MICROSTEPS;

FastAccelStepperEngine engine;
FastAccelStepper *stepper = nullptr;
ControlComms ctrl;

volatile int32_t enc_count = 0;
volatile uint8_t enc_state = 0;

/******************************************************************************
 * Encoder (decodificación de cuadratura por interrupciones)
 */

void IRAM_ATTR encoderISR() {
  static const int8_t table[16] = {0, -1, 1, 0, 1, 0, 0, -1,
                                   -1, 0, 0, 1, 0, 1, -1, 0};
  uint8_t s = (digitalRead(ENC_A_PIN) << 1) | digitalRead(ENC_B_PIN);
  enc_state = ((enc_state << 2) | s) & 0x0F;
  enc_count += table[enc_state];
}

// Ángulo del péndulo en grados, 0..360. 0 = posición al encender o reiniciar.
float get_encoder_angle() {
  long pos = enc_count % ENC_COUNTS_PER_REV;
  if (pos < 0) pos += ENC_COUNTS_PER_REV;
  return pos * (360.0f / ENC_COUNTS_PER_REV);
}

/******************************************************************************
 * Motor
 */

float get_stepper_angle() {
  long pos = stepper->getCurrentPosition() % STP_USTEPS_PER_REV;
  if (pos < 0) pos += STP_USTEPS_PER_REV;
  return pos * (360.0f / STP_USTEPS_PER_REV);
}

long deg_to_steps(float deg) {
  return (long)(deg * STP_USTEPS_PER_REV / 360.0f);
}

void set_stepper_home() {
  stepper->forceStopAndNewPosition(0);
}

/******************************************************************************
 * Main
 */

void setup() {
  Serial.begin(BAUD_RATE);
  ctrl.init(Serial, CTRL_DEBUG);

  pinMode(ENC_A_PIN, INPUT_PULLUP);
  pinMode(ENC_B_PIN, INPUT_PULLUP);
  enc_state = (digitalRead(ENC_A_PIN) << 1) | digitalRead(ENC_B_PIN);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B_PIN), encoderISR, CHANGE);

  engine.init();
  stepper = engine.stepperConnectToPin(STP_STEP_PIN);
  if (stepper == nullptr) {
    Serial.println("ERROR: no se pudo iniciar el motor (revisa STP_STEP_PIN)");
    while (true) delay(1000);
  }
  stepper->setDirectionPin(STP_DIR_PIN);
  if (STP_EN_PIN >= 0) {
    stepper->setEnablePin(STP_EN_PIN);   // activo en LOW (A4988/DRV8825)
    stepper->setAutoEnable(false);
    stepper->enableOutputs();            // mantener par para sujetar el brazo
  }
  stepper->setSpeedInHz(STP_MAX_SPEED_HZ);
  stepper->setAcceleration(STP_ACCEL);
  stepper->setCurrentPosition(0);
}

void loop() {
  int command;
  float action[NUM_ACTIONS];
  float observation[NUM_OBS];

  ControlComms::StatusCode rx_code =
      ctrl.receive_action<NUM_ACTIONS>(&command, action);

  if (rx_code == ControlComms::OK) {
    switch (command) {
      case CMD_SET_HOME:
        set_stepper_home();
        break;
      case CMD_MOVE_TO:
        stepper->moveTo(deg_to_steps(action[0]));
        break;
      case CMD_MOVE_BY:
        stepper->move(deg_to_steps(action[0]));
        break;
      case CMD_SET_STEP_MODE:
        // Con STEP/DIR los micropasos se eligen con jumpers (MICROSTEPS).
        set_stepper_home();
        break;
      default:
        break;
    }

    observation[0] = get_encoder_angle();
    observation[1] = get_stepper_angle();
    int status = stepper->isRunning() ? STATUS_STP_MOVING : STATUS_OK;
    ctrl.send_observation(status, millis(), false, observation, NUM_OBS);

  } else if (rx_code == ControlComms::ERROR) {
    Serial.println("Error receiving actions");
  }
}
