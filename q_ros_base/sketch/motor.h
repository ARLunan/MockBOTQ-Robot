// motor.h - one motor on a 1-direction-pin + 1-PWM-pin driver.
// PWM frequency is fixed by the VENTUNO Q core, so it is not a constructor argument.
#pragma once
#include <Arduino.h>
#include "mockbotq_config.h"

class Motor {
public:
  Motor(bool invert, int pwm_pin, int in_a) : invert_(invert), pwm_pin_(pwm_pin), in_a_(in_a) {}

  void begin() {                  // output low; safe to call first thing in setup()
    pinMode(pwm_pin_, OUTPUT);
    digitalWrite(pwm_pin_, LOW);
    pinMode(in_a_, OUTPUT);
    digitalWrite(in_a_, LOW);
  }

  // pwm: PWM_MIN..PWM_MAX, positive = forward. Capped at MAX_DUTY.
  void spin(int pwm) {
    const int cap = (int)(MAX_DUTY * PWM_MAX);
    if (pwm > cap) pwm = cap;
    if (pwm < -cap) pwm = -cap;
    if (pwm != 0) digitalWrite(in_a_, ((pwm > 0) != invert_) ? HIGH : LOW);
    analogWrite(pwm_pin_, pwm < 0 ? -pwm : pwm);
  }

private:
  bool invert_;
  int pwm_pin_, in_a_;
};
