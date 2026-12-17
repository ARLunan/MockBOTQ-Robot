// icm20948.h - minimal ICM-20948 accel + gyro reader over Wire. No magnetometer, no DMP.
#pragma once
#include <Arduino.h>
#include <Wire.h>

class Icm20948 {
public:
  bool begin(uint8_t addr, uint32_t hz) {
    addr_ = addr;
    (void)hz;   // Wire is started by the caller, which shares the bus with the INA237
    ok_ = false;
    if (!write(0x7F, 0x00)) return false;              // bank 0
    uint8_t id = 0;
    if (!read(0x00, &id, 1) || id != 0xEA) return false;  // WHO_AM_I
    if (!write(0x06, 0x80)) return false;              // PWR_MGMT_1: reset
    delay(100);
    write(0x7F, 0x00);
    if (!write(0x06, 0x01)) return false;              // wake, auto clock
    delay(50);
    if (!write(0x07, 0x00)) return false;              // all accel + gyro axes on
    if (!write(0x7F, 0x20)) return false;              // bank 2
    bool cfg = write(0x01, 0x1B);                      // gyro  +-500 dps, DLPF 3 (~51 Hz)
    cfg = write(0x14, 0x19) && cfg;                    // accel +-2 g,     DLPF 3 (~50 Hz)
    if (!write(0x7F, 0x00) || !cfg) return false;      // back to bank 0
    delay(50);
    ok_ = true;
    return true;
  }

  // accel in m/s^2, gyro in rad/s, sensor axes.
  bool sample(float accel[3], float gyro[3]) {
    uint8_t b[12];
    if (!ok_ || !read(0x2D, b, sizeof b)) { ok_ = false; return false; }
    for (int i = 0; i < 3; i++) {
      int16_t a = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
      int16_t g = (int16_t)((b[6 + 2 * i] << 8) | b[7 + 2 * i]);
      accel[i] = a * (9.80665f / 16384.0f);
      gyro[i]  = g * (0.017453293f / 65.5f);
    }
    return true;
  }

  bool ok() const { return ok_; }

private:
  uint8_t addr_ = 0x69;
  bool ok_ = false;

  bool write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
  }
  bool read(uint8_t reg, uint8_t *buf, size_t n) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr_, n) != n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
  }
};
