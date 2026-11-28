#pragma once
// ============================================================================
//  Lectura de encoders de cuadratura con el periférico PCNT del ESP32.
//  Cuenta x4 (los 4 flancos de A y B) sin interrupciones ni CPU: el PCNT lo
//  hace por hardware, así que no se pierden pulsos aunque el lazo tarde.
//  Requiere el core Arduino 2.x (driver/pcnt.h). platformio.ini fija 6.9.0.
// ============================================================================

#include <Arduino.h>
#include <driver/pcnt.h>

#include "roomba_config.h"

class WheelEncoder {
 public:
  // pinA / pinB: canales del encoder. unit: PCNT_UNIT_0 .. PCNT_UNIT_7.
  bool begin(int pinA, int pinB, pcnt_unit_t unit, bool invert = false) {
    unit_ = unit;
    invert_ = invert;
    lastRaw_ = 0;
    total_ = 0;

    // Canal 0: flancos de A, B como señal de control (sentido de giro).
    pcnt_config_t cfg = {};
    cfg.pulse_gpio_num = pinA;
    cfg.ctrl_gpio_num = pinB;
    cfg.lctrl_mode = PCNT_MODE_KEEP;
    cfg.hctrl_mode = PCNT_MODE_REVERSE;
    cfg.pos_mode = PCNT_COUNT_INC;
    cfg.neg_mode = PCNT_COUNT_DEC;
    cfg.counter_h_lim = LIMIT;
    cfg.counter_l_lim = -LIMIT;
    cfg.unit = unit;
    cfg.channel = PCNT_CHANNEL_0;
    if (pcnt_unit_config(&cfg) != ESP_OK) return false;

    // Canal 1: flancos de B, A como control -> cuadratura x4 completa.
    cfg.pulse_gpio_num = pinB;
    cfg.ctrl_gpio_num = pinA;
    cfg.lctrl_mode = PCNT_MODE_REVERSE;
    cfg.hctrl_mode = PCNT_MODE_KEEP;
    cfg.channel = PCNT_CHANNEL_1;
    if (pcnt_unit_config(&cfg) != ESP_OK) return false;

    // Filtro antiparásitos (ENC_FILTER_APB ciclos de APB, 80 MHz).
    pcnt_set_filter_value(unit, ENC_FILTER_APB);
    pcnt_filter_enable(unit);

    pcnt_counter_pause(unit);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);

    ready_ = true;
    return true;
  }

  // Cuentas desde la llamada anterior. Llamar con frecuencia (cada 10 ms):
  // el contador del PCNT es de 16 bits y se reajusta antes de desbordar.
  int32_t takeDelta() {
    if (!ready_) return 0;
    int16_t raw = 0;
    pcnt_get_counter_value(unit_, &raw);
    // La diferencia en 16 bits funciona aunque el contador cruce el cero.
    int32_t delta = static_cast<int32_t>(static_cast<int16_t>(raw - lastRaw_));
    lastRaw_ = raw;
    total_ += delta;

    if (raw > LIMIT - GUARD || raw < -LIMIT + GUARD) {
      pcnt_counter_clear(unit_);
      lastRaw_ = 0;
    }
    return invert_ ? -delta : delta;
  }

  int32_t total() const { return invert_ ? -total_ : total_; }

  bool ready() const { return ready_; }

 private:
  static constexpr int16_t LIMIT = 30000;  // límite del contador hardware
  static constexpr int16_t GUARD = 2000;   // margen para reajustar sin perder cuentas

  bool ready_ = false;
  bool invert_ = false;
  pcnt_unit_t unit_ = PCNT_UNIT_0;
  int16_t lastRaw_ = 0;
  int32_t total_ = 0;
};
