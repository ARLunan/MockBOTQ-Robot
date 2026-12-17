// kinematics.h - speed limits and unit conversions for the MCU, Linorobot2-style constructor.
// cmd_vel -> left/right wheel speed and the odometry are done in Python on the Linux side.
#pragma once
#include <math.h>

class Kinematics {
public:
  enum base { DIFFERENTIAL_DRIVE, SKID_STEER, MECANUM, LINO_BASE = SKID_STEER };

  Kinematics(base type, float motor_max_rpm, float max_rpm_ratio, float operating_voltage,
             float power_max_voltage, float wheel_diameter, float lr_wheels_distance)
    : type_(type), wheel_diameter_(wheel_diameter), lr_distance_(lr_wheels_distance) {
    float v = power_max_voltage < operating_voltage ? power_max_voltage : operating_voltage;
    if (v < 0) v = 0;
    max_rpm_ = v / operating_voltage * motor_max_rpm * max_rpm_ratio;
  }

  float getMaxRPM() const { return max_rpm_; }
  float getMaxWheelSpeed() const { return max_rpm_ * 2.0f * (float)M_PI / 60.0f; }  // rad/s
  static float toRPM(float rad_s) { return rad_s * 60.0f / (2.0f * (float)M_PI); }

private:
  base type_;
  float wheel_diameter_, lr_distance_;
  float max_rpm_;
};
