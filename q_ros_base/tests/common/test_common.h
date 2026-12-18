// test_common.h - shared by test_motors, test_sensors and test_acc.
// Same pins, same objects, same safety limits as the robot sketch, all read from mockbotq_config.h.
//
// Output goes to Monitor (RouterBridge). Nothing moves until a monitor is attached AND the
// countdown has finished. Type any character in the monitor to stop at once.
#pragma once
#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <math.h>
#include "mockbotq_config.h"
#include "encoder.h"
#include "motor.h"
#include "kinematics.h"
#include "icm20948.h"
#include "ina237.h"

static constexpr int NUM_WHEELS = 4;                // FL(M1) FR(M2) RL(M3) RR(M4)

Encoder motor1_encoder(MOTOR1_ENCODER_A, MOTOR1_ENCODER_B, COUNTS_PER_REV1, MOTOR1_ENCODER_INV);
Encoder motor2_encoder(MOTOR2_ENCODER_A, MOTOR2_ENCODER_B, COUNTS_PER_REV2, MOTOR2_ENCODER_INV);
Encoder motor3_encoder(MOTOR3_ENCODER_A, MOTOR3_ENCODER_B, COUNTS_PER_REV3, MOTOR3_ENCODER_INV);
Encoder motor4_encoder(MOTOR4_ENCODER_A, MOTOR4_ENCODER_B, COUNTS_PER_REV4, MOTOR4_ENCODER_INV);
Motor motor1_controller(MOTOR1_INV, MOTOR1_PWM, MOTOR1_IN_A);
Motor motor2_controller(MOTOR2_INV, MOTOR2_PWM, MOTOR2_IN_A);
Motor motor3_controller(MOTOR3_INV, MOTOR3_PWM, MOTOR3_IN_A);
Motor motor4_controller(MOTOR4_INV, MOTOR4_PWM, MOTOR4_IN_A);

static Encoder* const encoders[NUM_WHEELS] = {&motor1_encoder, &motor2_encoder,
                                              &motor3_encoder, &motor4_encoder};
static Motor* const motors[NUM_WHEELS] = {&motor1_controller, &motor2_controller,
                                          &motor3_controller, &motor4_controller};
static void encoder1Isr() { motor1_encoder.update(); }
static void encoder2Isr() { motor2_encoder.update(); }
static void encoder3Isr() { motor3_encoder.update(); }
static void encoder4Isr() { motor4_encoder.update(); }

static Icm20948 g_imu;
static Ina237 g_ina;

// ---------------------------------------------------------------- printing
// Floats are printed by hand with 2 decimals. Print::print(float) is not used: some versions of
// the arduino:zephyr core print "ovf" for ordinary values (fixed in 0.55.2), and printf needs
// float support that this core may not have.
static void sayFloat(float v) {
  if (isnan(v)) { Monitor.print("nan"); return; }
  if (isinf(v) || fabsf(v) > 2.0e7f) { Monitor.print(v < 0 ? "-big" : "big"); return; }
  const bool neg = v < 0;
  const long hundredths = lroundf(fabsf(v) * 100.0f);
  if (neg && hundredths != 0) Monitor.print('-');
  Monitor.print(hundredths / 100);
  Monitor.print('.');
  const long frac = hundredths % 100;
  if (frac < 10) Monitor.print('0');
  Monitor.print(frac);
}
static void sayOne(float v) { sayFloat(v); }
static void sayOne(double v) { sayFloat((float)v); }
template <typename T> static void sayOne(const T& v) { Monitor.print(v); }
template <typename... A> static void say(const A&... a) { (sayOne(a), ...); }
template <typename... A> static void sayln(const A&... a) { (sayOne(a), ...); Monitor.println(); }

// ---------------------------------------------------------------- outputs
static void stopAll() {
  for (int i = 0; i < NUM_WHEELS; i++) motors[i]->spin(0);
}

static void led(bool on) { digitalWrite(LED_BUILTIN, on ? LOW : HIGH); }   // active low

[[noreturn]] static void halt(const char* why) {    // motors off, then idle with a slow blink
  stopAll();
  sayln("== ", why);
  for (;;) { led(true); delay(100); led(false); delay(1900); }
}

// Any character typed in the monitor.
static bool keyPressed() {
  bool any = false;
  while (Monitor.available() > 0) { Monitor.read(); any = true; }
  return any;
}

static void abortIfKey() {
  if (keyPressed()) halt("ABORTED: key pressed, motors off");
}

// ---------------------------------------------------------------- start-up
static void beginOutputsOff() {       // first thing in setup(): everything low before anything else
  pinMode(LED_BUILTIN, OUTPUT);
  led(false);
  for (int i = 0; i < NUM_WHEELS; i++) motors[i]->begin();
}

static void beginMonitor() {          // blocks, blinking fast, until someone is watching
  Bridge.begin();
  while (!Monitor.begin(115200)) {
    led(true); delay(100); led(false); delay(100);
  }
  delay(200);
  keyPressed();                       // drop anything typed before the test started
}

static void beginEncoders() {
  motor1_encoder.begin(encoder1Isr);
  motor2_encoder.begin(encoder2Isr);
  motor3_encoder.begin(encoder3Isr);
  motor4_encoder.begin(encoder4Isr);
}

static void beginI2c() {
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
}

static void countdown(const char* what) {
  sayln("");
  sayln("!! ", what);
  sayln("!! Starting in ", (int)TEST_COUNTDOWN_S, " s. Type any character to abort.");
  for (int s = TEST_COUNTDOWN_S; s > 0; s--) {
    say(s, ' ');
    for (int k = 0; k < 10; k++) { led((k % 2) == 0); delay(100); abortIfKey(); }
  }
  sayln("go");
  led(false);
}

// ---------------------------------------------------------------- limits
// Total battery current, same limit as the robot. Returns false (and stops) over the limit.
// Without a working INA237 the current is not measured: the test warns once and carries on.
static float g_amps = NAN, g_volts = NAN;

static bool currentOk() {
  static uint32_t over_since = 0;       // like the robot: a start-up spike must last OVERCURRENT_MS
  if (!g_ina.ok()) return true;
  float a, v;
  if (!g_ina.sample(&a, &v)) return true;
  g_amps = a; g_volts = v;
  if (a <= OVERCURRENT_A) { over_since = 0; return true; }
  if (over_since == 0) over_since = millis();
  if (millis() - over_since < (uint32_t)OVERCURRENT_MS) return true;
  stopAll();
  sayln("!! ", a, " A for over ", (int)OVERCURRENT_MS, " ms is over OVERCURRENT_A (", (float)OVERCURRENT_A, "): motors off");
  return false;
}

static int dutyToPwm(float duty) {    // signed duty -> PWM counts; Motor::spin applies MAX_DUTY
  return (int)lroundf(duty * PWM_MAX);
}

static float wheelRadius() { return WHEEL_DIAMETER * 0.5f; }
static float rpmToMs(float rpm) { return rpm * 2.0f * (float)M_PI * wheelRadius() / 60.0f; }
