// ina237.h - minimal TI INA237 reader over Wire: shunt current and bus voltage.
// Current is computed from the shunt voltage, so SHUNT_CAL does not need programming.
#pragma once
#include <Arduino.h>
#include <Wire.h>

class Ina237 {
public:
  bool begin(uint8_t addr, float shunt_ohms) {
    addr_ = addr;
    shunt_ = shunt_ohms;
    ok_ = false;
    uint16_t id = 0;
    if (!read16(0x3E, &id) || id != 0x5449) return false;   // MANUFACTURER_ID = "TI"
    if (!write16(0x00, 0x0000)) return false;               // CONFIG: range +-163.84 mV
    // ADC_CONFIG: continuous shunt + bus, 540 us conversions, 4x averaging (~4.3 ms/update)
    if (!write16(0x01, 0xB000 | (4 << 9) | (4 << 6) | (4 << 3) | 1)) return false;
    delay(10);
    ok_ = true;
    return true;
  }

  bool sample(float *amps, float *volts) {
    uint16_t shunt = 0, bus = 0;
    if (!ok_ || !read16(0x04, &shunt) || !read16(0x05, &bus)) { ok_ = false; return false; }
    *amps = (int16_t)shunt * 5e-6f / shunt_;   // 5 uV per LSB
    *volts = (int16_t)bus * 3.125e-3f;         // 3.125 mV per LSB
    return true;
  }

  bool ok() const { return ok_; }

private:
  uint8_t addr_ = 0x40;
  float shunt_ = 0.015f;
  bool ok_ = false;

  bool write16(uint8_t reg, uint16_t val) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    Wire.write((uint8_t)(val >> 8));
    Wire.write((uint8_t)(val & 0xFF));
    return Wire.endTransmission() == 0;
  }
  bool read16(uint8_t reg, uint16_t *val) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr_, (size_t)2) != 2) return false;
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    *val = (uint16_t)((hi << 8) | lo);
    return true;
  }
};
