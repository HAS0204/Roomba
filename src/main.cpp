// ============================================================================
//  PRUEBAS — banco de tracción ESP32 DevKit V1 + L298N + encoders
//
//  Control por el monitor serial (115200 baudios, "send on enter" o filtro
//  directo, ver monitor/filter_direct.py):
//     w / s : avanzar / retroceder
//     a / d : girar a la izquierda / derecha (en el sitio)
//     x     : parar
//     + / - : subir / bajar la velocidad
//     t     : telemetría on/off
//     e     : diagnóstico de encoders (nivel y flancos de cada pin)
//     h     : ayuda
//
//  El PWM base es compartido; en avance recto los encoders equilibran el derecho.
//  Encoders: derecha PIN_ENC_R_A/B, izquierda PIN_ENC_L_A/B (ver roomba_config.h).
//
//  Cambios respecto a la versión anterior:
//   - Se activa el pull-up interno en los pines de encoder que lo tienen
//     (GPIO 34-39 NO lo tienen: necesitan resistencia externa de 4.7 kΩ a 3.3 V).
//   - Detección de encoder muerto: si una rueda recibe PWM y su encoder no da
//     cuentas durante 1.5 s, se avisa una vez, se excluye de la odometría y de la
//     parada por signo invertido. Si vuelve a contar, se reactiva solo.
//   - Tecla 'e': diagnóstico de los 4 pines de encoder (gira la rueda a mano).
//   - Los avisos de SIN PULSOS / SIGNO indican qué rueda falla.
//   - El avance web usa el encoder que funcione (izquierdo, o derecho si el
//     izquierdo falla).
// ============================================================================

#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <driver/gpio.h>

#include "roomba_config.h"
#include "roomba_encoders.h"
#include "roomba_imu.h"
#include "roomba_motors.h"
#include "roomba_web.h"

namespace {

constexpr float METERS_PER_REV = WHEEL_CIRCUMFERENCE_M;
constexpr float METERS_PER_TICK = METERS_PER_REV / CUENTAS_POR_VUELTA;
constexpr float DEG_PER_RAD = 180.0f / PI;
constexpr uint32_t ENC_DEAD_MS = 1500;  // PWM sin cuentas este tiempo = encoder muerto
constexpr uint32_t WEB_TELEMETRY_MS = 100;

WheelMotorController gMotors;
WheelEncoder gEncoderLeft;
WheelEncoder gEncoderRight;
Mpu6050 gImu;
bool gImuOk = false;

bool gMotorsActive = false;

float gSpeed = TEST_SPEED_DEFAULT;  // m/s (magnitud de la consigna)
float gLeftTrim = LEFT_SPEED_TRIM_DEFAULT;    // factor de la rueda izquierda
float gRightTrim = RIGHT_SPEED_TRIM_DEFAULT;  // factor de la rueda derecha
float gMotorPowerLimit = MOTOR_MAX_DUTY;
float gWheelSyncIntegral = 0.0f;
int8_t gDirLeft = 0;                // -1 atrás, 0 parado, +1 adelante
int8_t gDirRight = 0;
float gTargetLeft = 0.0f;           // m/s
float gTargetRight = 0.0f;

float gMeasuredLeft = 0.0f;         // m/s filtrados
float gMeasuredRight = 0.0f;
float gDutyLeft = 0.0f;             // -1..1 enviado al L298N
float gDutyRight = 0.0f;

bool gTelemetry = true;
bool gWebMoveActive = false;
bool gWebTurnActive = false;
bool gWebTurnSettling = false;
bool gWebMoveUsesRight = false;     // true si el avance web mide con el encoder derecho
bool gWebMoveUsesBoth = false;
int32_t gWebMoveStartTicksLeft = 0;
int32_t gWebMoveStartTicksRight = 0;
float gWebMoveLastProgressTicks = 0.0f;
float gWebTurnTargetDeg = 0.0f;
float gWebTurnProgressDeg = 0.0f;
float gWebTurnLastProgressDeg = 0.0f;
uint32_t gWebMoveStartMs = 0;
uint32_t gWebMoveLastProgressMs = 0;
uint32_t gWebTurnStartMs = 0;
uint32_t gWebTurnLastProgressMs = 0;
uint32_t gWebTurnSettleStartMs = 0;
uint32_t gLastControlMs = 0;
uint32_t gLastTelemetryMs = 0;
uint32_t gLastWebTelemetryMs = 0;
uint32_t gLastKeyMs = 0;
uint32_t gWrongSignSinceMs = 0;

// Salud de cada encoder.
bool gEncFailLeft = false;
bool gEncFailRight = false;
uint32_t gNoPulseSinceLeft = 0;
uint32_t gNoPulseSinceRight = 0;

// Cuentas acumuladas desde la última telemetría (para medias exactas).
int32_t gCountsAccumLeft = 0;
int32_t gCountsAccumRight = 0;

// Rumbo por odometría (encoders + distancia entre ruedas) y fusionado con la IMU.
float gYawOdomDeg = 0.0f;
float gYawFusedDeg = 0.0f;
float gEncoderOdomX = 0.0f;
float gEncoderOdomY = 0.0f;
float gEncoderOdomYawRad = 0.0f;

// Diagnóstico de pines de encoder (tecla 'e').
bool gDiag = false;
const int kDiagPins[4] = {PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B};
int gDiagLastLevel[4] = {0, 0, 0, 0};
uint32_t gDiagEdges[4] = {0, 0, 0, 0};
uint32_t gDiagLastPrintMs = 0;

float wrapDeg(float deg) {
  while (deg > 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

// GPIO 34..39 son solo entrada y no tienen pull-up interno.
bool pinHasInternalPullup(int pin) { return pin >= 0 && pin < 34; }

void enableEncoderPullups() {
  for (int i = 0; i < 4; ++i) {
    const int pin = kDiagPins[i];
    if (pinHasInternalPullup(pin)) {
      gpio_pullup_en(static_cast<gpio_num_t>(pin));
    }
  }
}

// ------------------------------------------------------------------ Serial
void printHelp() {
  Serial.println();
  Serial.println(F("===== Control de ruedas (WASD) ====="));
  Serial.println(F("  w : avanzar          s : retroceder"));
  Serial.println(F("  a : girar izquierda  d : girar derecha"));
  Serial.println(F("  x : parar"));
  Serial.println(F("  + : mas velocidad    - : menos velocidad"));
  Serial.println(F("  , : IZQUIERDA mas lenta   . : IZQUIERDA mas rapida"));
  Serial.println(F("  [ : DERECHA mas lenta     ] : DERECHA mas rapida"));
  Serial.println(F("  t : telemetria on/off   h : esta ayuda"));
  Serial.println(F("  r : poner a cero el rumbo (IMU + odometria)"));
  Serial.println(F("  e : diagnostico de encoders (gira la rueda a mano)"));
  Serial.println(F("  Prueba de una rueda:"));
  Serial.println(F("  1 : solo izquierda adelante   3 : solo izquierda atras"));
  Serial.println(F("  2 : solo derecha adelante     4 : solo derecha atras"));
  Serial.println(F("------------------------------------"));
}

void printSpeed() {
  Serial.printf("Velocidad: %.3f m/s | compensacion IZQ x%.2f DER x%.2f\n",
                gSpeed, gLeftTrim, gRightTrim);
}

// Recalcula las consignas a partir de dirección, velocidad y compensaciones.
void applyTargets() {
  gTargetLeft = static_cast<float>(gDirLeft) * gSpeed * gLeftTrim;
  gTargetRight = static_cast<float>(gDirRight) * gSpeed * gRightTrim;
  gWheelSyncIntegral = 0.0f;
}

void setDirection(int8_t left, int8_t right, const __FlashStringHelper *name,
                  bool preserveWebMotion = false) {
  if (!preserveWebMotion) {
    gWebMoveActive = false;
    gWebTurnActive = false;
  }
  gDirLeft = left;
  gDirRight = right;
  applyTargets();
  gLastKeyMs = millis();

  Serial.print(name);
  Serial.printf("  ->  L=%+.3f  R=%+.3f m/s\n", gTargetLeft, gTargetRight);
}

void finishWebMotion(const char *message, bool ok) {
  gWebMoveActive = false;
  gWebTurnActive = false;
  gWebTurnSettling = false;
  setDirection(0, 0, F("WEB"));
  sendWebStatus(message, ok);
}

bool startPreciseTurn(float targetAngleDeg) {
  if (!gImuOk || !gImu.calibrated()) return false;

  gWebMoveActive = false;
  gWebTurnActive = true;
  gWebTurnSettling = false;
  gWebTurnTargetDeg = targetAngleDeg;
  gWebTurnProgressDeg = 0.0f;
  gWebTurnLastProgressDeg = 0.0f;
  gWebTurnStartMs = millis();
  gWebTurnLastProgressMs = gWebTurnStartMs;
  if (targetAngleDeg > 0.0f) {
    setDirection(-1, +1, F("GIRO WEB IZQUIERDA"), true);
  } else {
    setDirection(+1, -1, F("GIRO WEB DERECHA"), true);
  }
  return true;
}

float webMoveProgressTicks() {
  const int32_t leftTicks = gEncoderLeft.total() - gWebMoveStartTicksLeft;
  const int32_t rightTicks = gEncoderRight.total() - gWebMoveStartTicksRight;
  if (gWebMoveUsesBoth) {
    return 0.5f * (static_cast<float>(leftTicks) + rightTicks);
  }
  return static_cast<float>(gWebMoveUsesRight ? rightTicks : leftTicks);
}

bool handleWebAction(WebAction action, float value) {
  switch (action) {
    case WebAction::SetMotorPower: {
      const float minPower = MOTOR_MIN_START_DUTY * MOTOR_MAX_DUTY;
      if (!isfinite(value) || value < minPower || value > MOTOR_MAX_DUTY) {
        return false;
      }
      gMotorPowerLimit = value;
      return true;
    }
    case WebAction::Stop:
      finishWebMotion("Movimiento detenido.", true);
      return true;
    case WebAction::Advance: {
      const bool leftUsable = gEncoderLeft.ready() && !gEncFailLeft;
      const bool rightUsable = gEncoderRight.ready() && !gEncFailRight;
      if (!leftUsable && !rightUsable) return false;
      gWebMoveUsesRight = !leftUsable;
      gWebMoveUsesBoth = leftUsable && rightUsable;
      gWebTurnActive = false;
      gWebMoveActive = true;
      gWebMoveStartTicksLeft = gEncoderLeft.total();
      gWebMoveStartTicksRight = gEncoderRight.total();
      gWebMoveLastProgressTicks = 0.0f;
      gWebMoveStartMs = millis();
      gWebMoveLastProgressMs = gWebMoveStartMs;
      setDirection(+1, +1, F("AVANCE WEB"), true);
      return true;
    }
    case WebAction::TurnLeft90:
      return startPreciseTurn(+90.0f);
    case WebAction::TurnRight90:
      return startPreciseTurn(-90.0f);
    case WebAction::TurnRight180:
      return startPreciseTurn(-180.0f);
  }
  return false;
}

void updateWebMotion(uint32_t now, float dt) {
  if (gWebMoveActive) {
    const float progressTicks = webMoveProgressTicks();
    if (progressTicks != gWebMoveLastProgressTicks) {
      gWebMoveLastProgressTicks = progressTicks;
      gWebMoveLastProgressMs = now;
    }

    const float distance = fabsf(progressTicks) * METERS_PER_TICK;
    if (distance >= WEB_ADVANCE_DISTANCE_M) {
      finishWebMotion("Avance completado.", true);
    } else if (now - gWebMoveStartMs >= WEB_ADVANCE_TIMEOUT_MS) {
      finishWebMotion("Avance detenido por tiempo límite.", false);
    } else if (now - gWebMoveLastProgressMs >= STALL_TIME_MS) {
      const char *message =
          gWebMoveUsesBoth
              ? "Avance detenido: encoders sin pulsos."
              : gWebMoveUsesRight
                    ? "Avance detenido: encoder derecho sin pulsos."
                    : "Avance detenido: encoder izquierdo sin pulsos.";
      finishWebMotion(message, false);
    }
  }

  if (!gWebTurnActive) return;

  gWebTurnProgressDeg += gImu.rateDps() * dt;
  if (fabsf(gWebTurnProgressDeg - gWebTurnLastProgressDeg) >= 0.5f) {
    gWebTurnLastProgressDeg = gWebTurnProgressDeg;
    gWebTurnLastProgressMs = now;
  }

  const float remainingDeg = gWebTurnTargetDeg - gWebTurnProgressDeg;
  if (now - gWebTurnStartMs >= WEB_TURN_TIMEOUT_MS) {
    finishWebMotion("Giro detenido por tiempo límite.", false);
    return;
  }
  if (gWebTurnSettling) {
    if (fabsf(remainingDeg) > TURN_TOL_DEG) {
      gWebTurnSettling = false;
      if (remainingDeg > 0.0f) {
        setDirection(-1, +1, F("CORRECCION DE GIRO"), true);
      } else {
        setDirection(+1, -1, F("CORRECCION DE GIRO"), true);
      }
    } else if (fabsf(gImu.rateDps()) <= TURN_STILL_DEG_S) {
      if (now - gWebTurnSettleStartMs >= TURN_SETTLE_MS) {
        finishWebMotion("Giro completado.", true);
      }
      return;
    } else {
      gWebTurnSettleStartMs = now;
      return;
    }
  }
  const bool reached = (gWebTurnTargetDeg > 0.0f)
                           ? remainingDeg <= TURN_TOL_DEG
                           : remainingDeg >= -TURN_TOL_DEG;
  if (reached) {
    gWebTurnSettling = true;
    gWebTurnSettleStartMs = now;
    setDirection(0, 0, F("ASENTANDO GIRO"), true);
    return;
  }
  if (gWebTurnTargetDeg * gWebTurnProgressDeg < -5.0f) {
    finishWebMotion("Giro detenido: el ángulo avanzó en sentido contrario.", false);
    return;
  }
  if (now - gWebTurnLastProgressMs >= WEB_TURN_STALL_MS) {
    finishWebMotion("Giro detenido: el ángulo no está cambiando.", false);
    return;
  }

  float turnRateDegS = constrain(remainingDeg * DefaultGains::TURN_KP,
                                 -TURN_W_MAX_DEG, TURN_W_MAX_DEG);
  if (fabsf(turnRateDegS) < TURN_W_MIN_DEG) {
    turnRateDegS = copysignf(TURN_W_MIN_DEG, turnRateDegS);
  }
  const float wheelSpeed =
      fabsf(turnRateDegS) * PI / 180.0f * WHEEL_BASE_M * 0.5f;
  if (remainingDeg > 0.0f) {
    gTargetLeft = -wheelSpeed * gLeftTrim;
    gTargetRight = wheelSpeed * gRightTrim;
  } else {
    gTargetLeft = wheelSpeed * gLeftTrim;
    gTargetRight = -wheelSpeed * gRightTrim;
  }
}

void changeSpeed(float delta) {
  gSpeed = constrain(gSpeed + delta, TEST_SPEED_MIN, TEST_SPEED_MAX);
  applyTargets();
  gLastKeyMs = millis();
  printSpeed();
}

void changeTrim(bool leftWheel, float delta) {
  float &trim = leftWheel ? gLeftTrim : gRightTrim;
  trim = constrain(trim + delta, SPEED_TRIM_MIN, SPEED_TRIM_MAX);
  applyTargets();
  gLastKeyMs = millis();
  Serial.printf("Compensacion %s: x%.2f  ->  L=%+.3f R=%+.3f m/s\n",
                leftWheel ? "IZQUIERDA" : "DERECHA", trim, gTargetLeft,
                gTargetRight);
}

void toggleDiag() {
  gDiag = !gDiag;
  if (gDiag) {
    for (int i = 0; i < 4; ++i) {
      gDiagLastLevel[i] = digitalRead(kDiagPins[i]);
      gDiagEdges[i] = 0;
    }
    gDiagLastPrintMs = millis();
    Serial.println(F("DIAGNOSTICO ENCODERS ON: gira cada rueda a mano."));
    Serial.println(F("  Si los flancos de un pin se quedan en 0, la senal no llega"));
    Serial.println(F("  (pull-up, VCC/GND del encoder o cable)."));
  } else {
    Serial.println(F("DIAGNOSTICO ENCODERS OFF"));
  }
}

void handleSerial() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    switch (c) {
      case 'w': case 'W': setDirection(+1, +1, F("AVANZAR")); break;
      case 's': case 'S': setDirection(-1, -1, F("RETROCEDER")); break;
      case 'a': case 'A': setDirection(-1, +1, F("GIRAR IZQUIERDA")); break;
      case 'd': case 'D': setDirection(+1, -1, F("GIRAR DERECHA")); break;
      case 'x': case 'X': case ' ':
        setDirection(0, 0, F("PARAR"));
        break;
      case '1': setDirection(+1, 0, F("SOLO IZQUIERDA adelante")); break;
      case '2': setDirection(0, +1, F("SOLO DERECHA adelante")); break;
      case '3': setDirection(-1, 0, F("SOLO IZQUIERDA atras")); break;
      case '4': setDirection(0, -1, F("SOLO DERECHA atras")); break;
      case '+': case '=': changeSpeed(+TEST_SPEED_STEP); break;
      case '-': case '_': changeSpeed(-TEST_SPEED_STEP); break;
      case '[': changeTrim(false, -SPEED_TRIM_STEP); break;
      case ']': changeTrim(false, +SPEED_TRIM_STEP); break;
      case ',': changeTrim(true, -SPEED_TRIM_STEP); break;
      case '.': changeTrim(true, +SPEED_TRIM_STEP); break;
      case 't': case 'T':
        gTelemetry = !gTelemetry;
        Serial.printf("Telemetria %s\n", gTelemetry ? "ON" : "OFF");
        break;
      case 'e': case 'E':
        toggleDiag();
        break;
      case 'r': case 'R':
        gImu.resetYaw();
        gYawOdomDeg = 0.0f;
        gYawFusedDeg = 0.0f;
        Serial.println(F("Rumbo (IMU, odometria y fusion) puesto a 0."));
        break;
      case 'h': case 'H': case '?':
        printHelp();
        printSpeed();
        break;
      case '\r': case '\n':
        break;
      default:
        Serial.printf("Tecla '%c' no valida. 'h' = ayuda.\n", c);
        break;
    }
  }
}

// ------------------------------------------------------- Salud de encoders
void checkOneEncoder(uint32_t now, bool driven, int32_t delta, bool &fail,
                     uint32_t &since, const char *name) {
  if (delta != 0) {
    since = 0;
    if (fail) {
      fail = false;
      Serial.printf("Encoder %s vuelve a contar: reactivado.\n", name);
    }
    return;
  }
  if (!driven) {
    since = 0;
    return;
  }
  if (since == 0) {
    since = now;
  } else if (!fail && static_cast<uint32_t>(now - since) >= ENC_DEAD_MS) {
    fail = true;
    Serial.printf("AVISO: encoder %s sin pulsos con el motor activo.\n", name);
    Serial.println(F("  Si la rueda SI gira: falla la senal del encoder."));
    Serial.println(F("  Si la rueda NO gira: falla el motor (L298N, ENB, IN3/IN4)."));
    Serial.println(F("  Se excluye de la odometria hasta que vuelva a contar."));
  }
}

void checkEncoderHealth(uint32_t now, int32_t deltaLeft, int32_t deltaRight) {
  const bool drivenLeft = gDirLeft != 0 && fabsf(gDutyLeft) > STALL_MIN_DUTY;
  const bool drivenRight = gDirRight != 0 && fabsf(gDutyRight) > STALL_MIN_DUTY;
  checkOneEncoder(now, drivenLeft, deltaLeft, gEncFailLeft, gNoPulseSinceLeft,
                  "IZQUIERDO");
  checkOneEncoder(now, drivenRight, deltaRight, gEncFailRight,
                  gNoPulseSinceRight, "DERECHO");
}

// ------------------------------------------------------------- Control
void runControl() {
  const uint32_t now = millis();
  const uint32_t elapsed = now - gLastControlMs;
  if (elapsed < CONTROL_PERIOD_MS) return;

  const float dt = static_cast<float>(elapsed) / 1000.0f;
  gLastControlMs = now;

  // La IMU se actualiza a la misma cadencia que el control (100 Hz).
  if (gImuOk) gImu.update(dt);

  // Se leen los encoders siempre, aunque esté parado, para no acumular.
  const int32_t deltaLeft = gEncoderLeft.takeDelta();
  const int32_t deltaRight = gEncoderRight.takeDelta();
  gCountsAccumLeft += deltaLeft;
  gCountsAccumRight += deltaRight;
  const float instantLeft =
      static_cast<float>(deltaLeft) * METERS_PER_TICK / dt;
  const float instantRight =
      static_cast<float>(deltaRight) * METERS_PER_TICK / dt;
  // Filtro paso bajo: 1 cuenta ≈ 0.014 m/s, así que conviene suavizar.
  gMeasuredLeft += 0.3f * (instantLeft - gMeasuredLeft);
  gMeasuredRight += 0.3f * (instantRight - gMeasuredRight);
  checkEncoderHealth(now, deltaLeft, deltaRight);
  if (gEncoderLeft.ready() && gEncoderRight.ready() && !gEncFailLeft &&
      !gEncFailRight) {
    const float distanceLeft = deltaLeft * METERS_PER_TICK;
    const float distanceRight = deltaRight * METERS_PER_TICK;
    const float distanceCenter = 0.5f * (distanceLeft + distanceRight);
    const float deltaYaw = (distanceRight - distanceLeft) / WHEEL_BASE_M;
    const float midpointYaw = gEncoderOdomYawRad + 0.5f * deltaYaw;
    gEncoderOdomX += distanceCenter * cosf(midpointYaw);
    gEncoderOdomY += distanceCenter * sinf(midpointYaw);
    gEncoderOdomYawRad += deltaYaw;
  }
  updateWebMotion(now, dt);

  // Rumbo por odometría: omega = (vR - vL) / distancia entre ruedas.
  // Solo es válido con los dos encoders sanos; si no, se usa solo la IMU.
  if (gImuOk) {
    if (!gEncFailLeft && !gEncFailRight) {
      const float omegaOdom = (gMeasuredRight - gMeasuredLeft) / WHEEL_BASE_M;
      gYawOdomDeg = wrapDeg(gYawOdomDeg + omegaOdom * DEG_PER_RAD * dt);
      const float diff = wrapDeg(gYawOdomDeg - gImu.yawDeg());
      gYawFusedDeg = wrapDeg(gImu.yawDeg() + (1.0f - GYRO_BETA) * diff);
    } else {
      gYawOdomDeg = gImu.yawDeg();  // se re-sincroniza para cuando vuelva
      gYawFusedDeg = gImu.yawDeg();
    }
  }

  // Seguridad: detenerse si un encoder sano registra movimiento contrario a la consigna.
  const bool wrongSign =
      (!gEncFailLeft && gDirLeft != 0 && (gMeasuredLeft * gTargetLeft) < -0.005f) ||
      (!gEncFailRight && gDirRight != 0 && (gMeasuredRight * gTargetRight) < -0.005f);
  if (wrongSign) {
    if (gWrongSignSinceMs == 0) {
      gWrongSignSinceMs = now;
    } else if (static_cast<uint32_t>(now - gWrongSignSinceMs) > 1000) {
      gWrongSignSinceMs = 0;
      const bool webMotionActive = gWebMoveActive || gWebTurnActive;
      setDirection(0, 0, F("PARADA DE SEGURIDAD"));
      Serial.println(F("Encoder con signo invertido: corrige LEFT_ENC_INVERT o RIGHT_ENC_INVERT."));
      if (webMotionActive) {
        sendWebStatus("Movimiento detenido: un encoder cuenta al revés.", false);
      }
      return;
    }
  } else {
    gWrongSignSinceMs = 0;
  }

  if (TEST_COMMAND_TIMEOUT_MS > 0 && (gDirLeft != 0 || gDirRight != 0) &&
      static_cast<uint32_t>(now - gLastKeyMs) >= TEST_COMMAND_TIMEOUT_MS) {
    setDirection(0, 0, F("PARADA AUTOMATICA (sin teclas)"));
  }

  const bool moving = (gDirLeft != 0 || gDirRight != 0);
  if (!moving) {
    if (gMotorsActive) {
      gMotors.stop();
      gMotorsActive = false;
      gDutyLeft = 0.0f;
      gDutyRight = 0.0f;
    }
    return;
  }

  const float targetMagnitude =
      gTargetLeft != 0.0f && gTargetRight != 0.0f
          ? 0.5f * (fabsf(gTargetLeft) + fabsf(gTargetRight))
          : fabsf(gTargetLeft != 0.0f ? gTargetLeft : gTargetRight);
  const float maxNormalizedDuty = gMotorPowerLimit / MOTOR_MAX_DUTY;
  const float sharedMagnitude = constrain(
      fmaxf(targetMagnitude / TEST_SPEED_MAX, MOTOR_MIN_START_DUTY), 0.0f,
      maxNormalizedDuty);
  const bool balanceStraightWheels =
      gDirLeft != 0 && gDirLeft == gDirRight && gEncoderLeft.ready() &&
      gEncoderRight.ready() && !gEncFailLeft && !gEncFailRight &&
      fabsf(fabsf(gTargetLeft) - fabsf(gTargetRight)) < 0.001f;
  float rightCorrection = 0.0f;
  if (balanceStraightWheels) {
    const float speedError = fabsf(gMeasuredLeft) - fabsf(gMeasuredRight);
    gWheelSyncIntegral =
        constrain(gWheelSyncIntegral + speedError * dt, -0.05f, 0.05f);
    rightCorrection = constrain(
        DefaultGains::WHEEL_KP * speedError +
            DefaultGains::WHEEL_KI * gWheelSyncIntegral,
        -0.35f, 0.35f);
  } else {
    gWheelSyncIntegral = 0.0f;
  }
  const float rightMagnitude =
      constrain(sharedMagnitude + rightCorrection,
                fmaxf(DefaultGains::WHEEL_PWM_MIN, STALL_MIN_DUTY),
                maxNormalizedDuty);
  gDutyLeft = (gTargetLeft == 0.0f)
                  ? 0.0f
                  : copysignf(sharedMagnitude, gTargetLeft);
  gDutyRight = (gTargetRight == 0.0f)
                   ? 0.0f
                   : copysignf(rightMagnitude, gTargetRight);

  if (!gMotors.setSpeeds(gDutyLeft, gDutyRight)) {
    Serial.println(F("ERROR: fallo al escribir el PWM de los motores."));
    gMotors.stop();
    gMotorsActive = false;
    gDutyLeft = 0.0f;
    gDutyRight = 0.0f;
    gDirLeft = 0;
    gDirRight = 0;
    gTargetLeft = 0.0f;
    gTargetRight = 0.0f;
    return;
  }
  gMotorsActive = true;
}

// ----------------------------------------------------- Diagnóstico de pines
void pollDiag() {
  if (!gDiag) return;
  for (int i = 0; i < 4; ++i) {
    const int level = digitalRead(kDiagPins[i]);
    if (level != gDiagLastLevel[i]) {
      gDiagLastLevel[i] = level;
      ++gDiagEdges[i];
    }
  }
  const uint32_t now = millis();
  if (now - gDiagLastPrintMs < 1000) return;
  gDiagLastPrintMs = now;
  Serial.printf(
      "DIAG | IZQ A(GPIO%d)=%d flancos=%lu  B(GPIO%d)=%d flancos=%lu | "
      "DER A(GPIO%d)=%d flancos=%lu  B(GPIO%d)=%d flancos=%lu\n",
      kDiagPins[0], gDiagLastLevel[0], static_cast<unsigned long>(gDiagEdges[0]),
      kDiagPins[1], gDiagLastLevel[1], static_cast<unsigned long>(gDiagEdges[1]),
      kDiagPins[2], gDiagLastLevel[2], static_cast<unsigned long>(gDiagEdges[2]),
      kDiagPins[3], gDiagLastLevel[3], static_cast<unsigned long>(gDiagEdges[3]));
  for (int i = 0; i < 4; ++i) gDiagEdges[i] = 0;
}

// ----------------------------------------------------------- Telemetría
void printTelemetry() {
  const uint32_t now = millis();
  if ((now - gLastTelemetryMs) < TEST_TELEMETRY_MS) return;

  const uint32_t elapsedMs = now - gLastTelemetryMs;
  gLastTelemetryMs = now;

  // Media exacta sobre toda la ventana de telemetría (no una sola muestra).
  const float window = static_cast<float>(elapsedMs) / 1000.0f;
  const float avgLeft =
      (window > 0.0f)
          ? static_cast<float>(gCountsAccumLeft) * METERS_PER_TICK / window
          : 0.0f;
  const float avgRight =
      (window > 0.0f)
          ? static_cast<float>(gCountsAccumRight) * METERS_PER_TICK / window
          : 0.0f;
  gCountsAccumLeft = 0;
  gCountsAccumRight = 0;

  // RPM de la rueda = (velocidad_m_s / circunferencia_m) * 60
  const float rpmLeft = (avgLeft / METERS_PER_REV) * 60.0f;
  const float rpmRight = (avgRight / METERS_PER_REV) * 60.0f;
  if (!gTelemetry) return;

  const bool noPulsesLeft =
      gDirLeft != 0 && fabsf(gDutyLeft) > STALL_MIN_DUTY &&
      fabsf(gMeasuredLeft) < 0.005f;
  const bool noPulsesRight =
      gDirRight != 0 && fabsf(gDutyRight) > STALL_MIN_DUTY &&
      fabsf(gMeasuredRight) < 0.005f;
  const char *encoderStatusLeft =
      !gEncoderLeft.ready()
          ? "NO DISPONIBLE"
          : (gEncFailLeft || noPulsesLeft) ? "SIN PULSOS" : "LISTO";
  const char *encoderStatusRight =
      !gEncoderRight.ready()
          ? "NO DISPONIBLE"
          : (gEncFailRight || noPulsesRight) ? "SIN PULSOS" : "LISTO";

  Serial.printf(
      "[%6.2fs] obj L=%+.3f R=%+.3f | real L=%+.3f R=%+.3f m/s | "
      "PWM L=%+.2f R=%+.2f\n",
      static_cast<double>(now) / 1000.0, gTargetLeft, gTargetRight, avgLeft,
      avgRight, gDutyLeft, gDutyRight);
  Serial.printf(
      "          RPM L=%+.1f R=%+.1f | cuentas L=%ld R=%ld\n",
      rpmLeft, rpmRight, static_cast<long>(gEncoderLeft.total()),
      static_cast<long>(gEncoderRight.total()));
  Serial.printf("          Encoder L=%s R=%s\n", encoderStatusLeft,
                encoderStatusRight);

  if (gImuOk) {
    Serial.printf("\n          RUMBO: %+.1f deg | giro %+.1f deg/s | odo %+.1f deg%s",
                  gYawFusedDeg, gImu.rateDps(), gYawOdomDeg,
                  (gEncFailLeft || gEncFailRight) ? " (solo IMU)" : "");
  }

  // Aviso de atasco / encoder desconectado, por rueda.
  const bool wrongSignLeft =
      gDirLeft != 0 && (gMeasuredLeft * gTargetLeft) < -0.005f;
  const bool wrongSignRight =
      gDirRight != 0 && (gMeasuredRight * gTargetRight) < -0.005f;

  if (noPulsesLeft) Serial.print(F("  <-- IZQ SIN PULSOS"));
  if (noPulsesRight) Serial.print(F("  <-- DER SIN PULSOS"));
  if (wrongSignLeft) Serial.print(F("  <-- IZQ SIGNO AL REVES (LEFT_ENC_INVERT)"));
  if (wrongSignRight) Serial.print(F("  <-- DER SIGNO AL REVES (RIGHT_ENC_INVERT)"));
  Serial.println();
}

void sendWebTelemetry() {
  const uint32_t now = millis();
  if (now - gLastWebTelemetryMs < WEB_TELEMETRY_MS) return;
  gLastWebTelemetryMs = now;

  const bool encoderOdomReady =
      gEncoderLeft.ready() && gEncoderRight.ready() && !gEncFailLeft &&
      !gEncFailRight;
  const float rpmLeft = (gMeasuredLeft / METERS_PER_REV) * 60.0f;
  const float rpmRight = (gMeasuredRight / METERS_PER_REV) * 60.0f;
  handleWebSocketClients(
      rpmLeft, rpmRight, gImu.rateDps(), gYawOdomDeg, gYawFusedDeg,
      gMeasuredLeft, gMeasuredRight, gDutyLeft, gDutyRight,
      gImuOk && gImu.calibrated(),
      gDirLeft != 0 || gDirRight != 0 || gWebMoveActive || gWebTurnActive,
      gMotorPowerLimit, gEncoderOdomX, gEncoderOdomY, gEncoderOdomYawRad,
      encoderOdomReady);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println(F("PRUEBAS - traccion ESP32 + L298N + encoders"));
  Serial.printf("Pines motor: IZQ ENA=%d IN1=%d IN2=%d | DER ENB=%d IN3=%d IN4=%d\n",
                PIN_L_EN, PIN_L_IN1, PIN_L_IN2, PIN_R_EN, PIN_R_IN1, PIN_R_IN2);
  Serial.printf("Pines encoder: IZQ A=%d B=%d | DER A=%d B=%d\n",
                PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B);
  Serial.printf("Inversion: motor IZQ=%s DER=%s | encoder IZQ=%s DER=%s\n",
                LEFT_MOTOR_INVERT ? "SI" : "NO",
                RIGHT_MOTOR_INVERT ? "SI" : "NO",
                LEFT_ENC_INVERT ? "SI" : "NO",
                RIGHT_ENC_INVERT ? "SI" : "NO");

  if (!gMotors.begin()) {
    Serial.println(F("ERROR: no se pudo iniciar el PWM del L298N."));
    Serial.println(F("Revisa ENA/ENB y quita los jumpers del modulo."));
    while (true) delay(1000);
  }

  const bool leftOk =
      gEncoderLeft.begin(PIN_ENC_L_A, PIN_ENC_L_B, PCNT_UNIT_0, LEFT_ENC_INVERT);
  const bool rightOk =
      gEncoderRight.begin(PIN_ENC_R_A, PIN_ENC_R_B, PCNT_UNIT_1, RIGHT_ENC_INVERT);
  enableEncoderPullups();  // después de begin(), para que el PCNT no lo deshaga
  Serial.printf("Encoders: IZQ=%s, DER=%s\n",
                leftOk ? "OK" : "no disponible",
                rightOk ? "OK" : "no disponible");
  for (int i = 0; i < 4; ++i) {
    if (!pinHasInternalPullup(kDiagPins[i])) {
      Serial.printf("  OJO: GPIO%d no tiene pull-up interno: necesita 4.7k a 3.3V.\n",
                    kDiagPins[i]);
    }
  }

  gImuOk = gImu.begin();
  if (!gImuOk) {
    Serial.println(F("AVISO: el MPU6050 no responde (SDA=21, SCL=22, 0x68)."));
    Serial.println(F("        Revisa VCC a 3V3, GND y que SDA/SCL no esten cruzados."));
  } else {
    Serial.printf("MPU6050 detectado (WHO_AM_I=0x%02X). Calibrando giroscopio...\n",
                  gImu.whoAmI());
    if (!gImu.calibrate(IMU_CAL_SAMPLES)) {
      Serial.println(F("AVISO: calibracion del MPU6050 fallida."));
    } else {
      Serial.printf("Sesgo del giroscopio: %+.2f deg/s (ruido %.2f deg/s)\n",
                    gImu.biasDps(), gImu.calStdDps());
      if (gImu.calStdDps() > IMU_CAL_MAX_STD_DPS) {
        Serial.println(F("AVISO: el robot se movio durante la calibracion; repite con el robot quieto."));
      }
    }
  }

  printHelp();
  printSpeed();

  gLastControlMs = millis();
  gLastTelemetryMs = millis();
  gLastWebTelemetryMs = millis();
  gLastKeyMs = millis();

  if (initWebSocketServer(handleWebAction)) {
    Serial.printf("Wi-Fi AP: %s | clave: %s | interfaz: http://%s\n", AP_SSID,
                  AP_PASSWORD, WiFi.softAPIP().toString().c_str());
  } else {
    Serial.println(F("ERROR: no se pudo iniciar el punto de acceso Wi-Fi."));
  }
}

void loop() {
  serviceWebSocket();
  handleSerial();
  runControl();
  pollDiag();
  printTelemetry();
  sendWebTelemetry();
}