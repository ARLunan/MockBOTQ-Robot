// pid.h - PID in the Linorobot2 form (gains are per control period), with anti-windup.
#pragma once

class PID {
public:
  PID(float min_out, float max_out, float kp, float ki, float kd)
    : min_(min_out), max_(max_out), kp_(kp), ki_(ki), kd_(kd) {}

  float compute(float setpoint, float measured) {
    const float error = setpoint - measured;
    integral_ += error;
    if (ki_ > 0) {                // the integral term alone can never exceed the output range
      if (integral_ > max_ / ki_) integral_ = max_ / ki_;
      if (integral_ < min_ / ki_) integral_ = min_ / ki_;
    }
    const float derivative = first_ ? 0.0f : error - prev_;
    first_ = false;
    prev_ = error;
    float out = kp_ * error + ki_ * integral_ + kd_ * derivative;
    if (out > max_) out = max_;
    if (out < min_) out = min_;
    return out;
  }

  void reset() { integral_ = 0; prev_ = 0; first_ = true; }

private:
  float min_, max_, kp_, ki_, kd_;
  float integral_ = 0, prev_ = 0;
  bool first_ = true;
};
