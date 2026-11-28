#pragma once

#include <Arduino.h>
#include <math.h>
#include "roomba_config.h"

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

class WheelMotorController {
 public:
  bool begin() {
    if (ready_) return true;

    pinMode(PIN_L_EN, OUTPUT);
    pinMode(PIN_L_IN1, OUTPUT);
    pinMode(PIN_L_IN2, OUTPUT);
    pinMode(PIN_R_EN, OUTPUT);
    pinMode(PIN_R_IN1, OUTPUT);
    pinMode(PIN_R_IN2, OUTPUT);
    digitalWrite(PIN_L_EN, LOW);
    digitalWrite(PIN_L_IN1, LOW);
    digitalWrite(PIN_L_IN2, LOW);
    digitalWrite(PIN_R_EN, LOW);
    digitalWrite(PIN_R_IN1, LOW);
    digitalWrite(PIN_R_IN2, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    if (!ledcAttach(PIN_L_EN, PWM_FREQ_HZ, PWM_BITS)) return false;
    if (!ledcAttach(PIN_R_EN, PWM_FREQ_HZ, PWM_BITS)) {
      ledcDetach(PIN_L_EN);
      return false;
    }
#else
    if (ledcSetup(LEDC_CH_L, PWM_FREQ_HZ, PWM_BITS) == 0) return false;
    if (ledcSetup(LEDC_CH_R, PWM_FREQ_HZ, PWM_BITS) == 0) return false;
    ledcAttachPin(PIN_L_EN, LEDC_CH_L);
    ledcAttachPin(PIN_R_EN, LEDC_CH_R);
#endif

    ready_ = true;
    if (!stop()) {
      ready_ = false;
      return false;
    }
    return true;
  }

  // Speeds are normalized from -1.0 (reverse) to 1.0 (forward).
  bool setSpeeds(float left, float right) {
    if (!ready_) return false;
    if (!isfinite(left) || !isfinite(right)) {
      stop();
      return false;
    }

    left = constrain(left, -1.0f, 1.0f);
    right = constrain(right, -1.0f, 1.0f);
    if (!applyMotor(left, PIN_L_EN, PIN_L_IN1, PIN_L_IN2, LEDC_CH_L,
                    LEFT_MOTOR_INVERT, LEFT_MOTOR_MAX_DUTY) ||
        !applyMotor(right, PIN_R_EN, PIN_R_IN1, PIN_R_IN2, LEDC_CH_R,
                    RIGHT_MOTOR_INVERT, RIGHT_MOTOR_MAX_DUTY)) {
      stop();
      return false;
    }
    return true;
  }

  bool stop() {
    if (!ready_) return false;
    const bool leftStopped = writePwm(PIN_L_EN, LEDC_CH_L, 0);
    const bool rightStopped = writePwm(PIN_R_EN, LEDC_CH_R, 0);
    digitalWrite(PIN_L_IN1, LOW);
    digitalWrite(PIN_L_IN2, LOW);
    digitalWrite(PIN_R_IN1, LOW);
    digitalWrite(PIN_R_IN2, LOW);
    return leftStopped && rightStopped;
  }

 private:
  bool ready_ = false;

  bool writePwm(int pin, uint8_t channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    return ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(channel, duty);
    return true;
#endif
  }

  bool applyMotor(float speed, int enablePin, int in1, int in2,
                  uint8_t channel, bool invert, float maxDuty) {
    const uint32_t maxPwm = (1UL << PWM_BITS) - 1UL;
    const uint32_t duty = static_cast<uint32_t>(
        fabsf(speed) * maxDuty * maxPwm + 0.5f);
    if (!writePwm(enablePin, channel, 0)) return false;

    const bool forward = (speed >= 0.0f) != invert;
    digitalWrite(in1, forward ? HIGH : LOW);
    digitalWrite(in2, forward ? LOW : HIGH);
    return writePwm(enablePin, channel, duty);
  }
};
