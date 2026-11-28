#pragma once
// ============================================================================
//  MPU6050 por I2C (GY-521): giroscopio Z para medir el ángulo de giro (yaw).
//  Cableado: SDA = GPIO21, SCL = GPIO22, VCC = 3V3, GND = GND.
//  Sin magnetómetro el yaw se integra solo con el giroscopio: hay una deriva
//  lenta, por eso se calibra el sesgo al arrancar y se puede poner a cero con 'r'.
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "roomba_config.h"

class Mpu6050 {
 public:
  bool begin() {
    Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    uint8_t who = 0;
    if (!readRegs(0x75, &who, 1)) return false;  // WHO_AM_I
    who_ = who;

    if (!writeReg(0x6B, 0x00)) return false;  // PWR_MGMT_1: salir de sleep
    delay(50);
    writeReg(0x19, 0x04);  // SMPLRT_DIV: 1 kHz / 5 = 200 Hz
    writeReg(0x1A, 0x03);  // CONFIG: filtro paso bajo 44 Hz
    writeReg(0x1B, 0x08);  // GYRO_CONFIG: ±500 °/s -> 65.5 LSB/(°/s)
    writeReg(0x1C, 0x00);  // ACCEL_CONFIG: ±2 g
    delay(10);

    present_ = true;
    return true;
  }

  // Mide el sesgo del giroscopio con el robot quieto.
  bool calibrate(uint16_t samples) {
    if (!present_) return false;

    double sum = 0.0;
    double sumSq = 0.0;
    uint16_t valid = 0;
    for (uint16_t i = 0; i < samples; ++i) {
      int16_t raw = 0;
      if (readGyroRawZ(raw)) {
        const double value = static_cast<double>(raw) / GYRO_LSB_PER_DPS;
        sum += value;
        sumSq += value * value;
        ++valid;
      }
      delay(3);
    }
    if (valid < samples / 2) return false;

    const double mean = sum / valid;
    double variance = sumSq / valid - mean * mean;
    if (variance < 0.0) variance = 0.0;

    biasDps_ = static_cast<float>(mean);
    calStdDps_ = static_cast<float>(sqrt(variance));
    calibrated_ = true;
    return true;
  }

  // Integra el giroscopio. Devuelve el ángulo acumulado en grados (-180..180).
  float update(float dtSeconds) {
    if (!present_ || dtSeconds <= 0.0f) return yawDeg_;

    int16_t raw = 0;
    if (readGyroRawZ(raw)) {
      const float dps = static_cast<float>(raw) / GYRO_LSB_PER_DPS - biasDps_;
      rateDps_ = IMU_YAW_SIGN * dps;
      yawDeg_ += rateDps_ * dtSeconds;
      if (yawDeg_ > 180.0f) {
        yawDeg_ -= 360.0f;
      } else if (yawDeg_ < -180.0f) {
        yawDeg_ += 360.0f;
      }
    }
    return yawDeg_;
  }

  void resetYaw() { yawDeg_ = 0.0f; }

  bool present() const { return present_; }
  bool calibrated() const { return calibrated_; }
  uint8_t whoAmI() const { return who_; }
  float yawDeg() const { return yawDeg_; }
  float rateDps() const { return rateDps_; }
  float biasDps() const { return biasDps_; }
  float calStdDps() const { return calStdDps_; }

 private:
  static constexpr float GYRO_LSB_PER_DPS = 65.5f;  // fondo de escala ±500 °/s
  static constexpr uint8_t REG_GYRO_ZOUT_H = 0x47;

  bool writeReg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(IMU_I2C_ADDRESS);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }

  bool readRegs(uint8_t reg, uint8_t *buffer, size_t length) {
    Wire.beginTransmission(IMU_I2C_ADDRESS);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;

    const uint8_t received = Wire.requestFrom(
        static_cast<uint8_t>(IMU_I2C_ADDRESS), static_cast<uint8_t>(length));
    if (received != length) return false;

    for (size_t i = 0; i < length; ++i) buffer[i] = Wire.read();
    return true;
  }

  bool readGyroRawZ(int16_t &value) {
    uint8_t data[2] = {0, 0};
    if (!readRegs(REG_GYRO_ZOUT_H, data, 2)) return false;
    value = static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
    return true;
  }

  bool present_ = false;
  bool calibrated_ = false;
  uint8_t who_ = 0;
  float biasDps_ = 0.0f;
  float calStdDps_ = 0.0f;
  float rateDps_ = 0.0f;
  float yawDeg_ = 0.0f;
};
