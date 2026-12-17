// encoder.h - quadrature encoder. Interrupt on both edges of A, B gives the direction.
#pragma once
#include <Arduino.h>

class Encoder {
public:
  Encoder(int pin_a, int pin_b, float counts_per_rev, bool invert)
    : pin_a_(pin_a), pin_b_(pin_b), cpr_(counts_per_rev), sign_(invert ? -1 : 1) {}

  void begin(void (*isr)()) {
    pinMode(pin_a_, INPUT_PULLUP);
    pinMode(pin_b_, INPUT_PULLUP);
    attachInterrupt(pin_a_, isr, CHANGE);
  }

  void update() {                 // called from the ISR
    bool a = digitalRead(pin_a_), b = digitalRead(pin_b_);
    count_ = count_ + ((a != b) ? sign_ : -sign_);
  }

  void add(int32_t n) { count_ = count_ + n; }   // fake encoders, milestone 1
  int32_t read() const { return count_; }
  float countsPerRev() const { return cpr_; }

  // Wheel RPM since the previous call. Call once per control period.
  float getRPM(float dt) {
    const int32_t now = count_;
    const float raw = (now - last_) * 60.0f / (cpr_ * dt);
    last_ = now;
    rpm_ += 0.5f * (raw - rpm_);  // light filter against count quantisation
    return rpm_;
  }

private:
  int pin_a_, pin_b_;
  float cpr_;
  int sign_;
  volatile int32_t count_ = 0;
  int32_t last_ = 0;
  float rpm_ = 0.0f;
};
