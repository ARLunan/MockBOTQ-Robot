// test_acc - measure speed, acceleration and stopping distance, like linorobot2_hardware/test_acc.
// Runs TEST_ACC_RUNS short runs on the FLOOR, alternating linear and rotation:
//   run 0 forward, 1 spin left, 2 reverse, 3 spin right, 4 forward ...
// Each run drives all four wheels open loop (no PID) at TEST_PWM_DUTY for TEST_ACC_RECORD_MS and
// samples every TEST_ACC_TICK_MS. It then reports, from the wheel encoders and the IMU:
//   max velocity, max acceleration, time to 90 % of max velocity, distance to stop.
// At the end it prints values you can paste into mockbotq_config.h.
//
// SPACE: about 0.5 m ahead and behind, and room to spin. Keep your hand near the power switch.
// Stops at OVERCURRENT_A, and when any character is typed in the monitor.
// The IMU columns assume its x axis points forward and z up; if it is mounted otherwise they
// will read near zero, which does not affect the wheel numbers.
#include "test_common.h"

static constexpr int MAX_SAMPLES = (TEST_ACC_RECORD_MS / TEST_ACC_TICK_MS) + 2;
static float vel[MAX_SAMPLES];     // wheel-derived: m/s (linear runs) or rad/s (rotation runs)
static float imu_a[MAX_SAMPLES];   // IMU accel x, m/s^2
static float imu_w[MAX_SAMPLES];   // IMU gyro z, rad/s

struct RunResult {
  bool linear = true, ran = false;
  float max_vel = 0, max_acc = 0, t90_ms = -1, stop = 0, imu_peak_acc = 0, imu_peak_gyro = 0;
};
static RunResult runs[TEST_ACC_RUNS];

// Left side = FL + RL, right side = FR + RR, both m/s along the wheel.
static void sideSpeeds(float dt, float* left, float* right) {
  float r[NUM_WHEELS];
  for (int i = 0; i < NUM_WHEELS; i++) r[i] = rpmToMs(encoders[i]->getRPM(dt));
  *left = 0.5f * (r[0] + r[2]);
  *right = 0.5f * (r[1] + r[3]);
}

static float value(bool linear, float left, float right) {
  return linear ? 0.5f * (left + right)
                : (right - left) / ((float)LR_WHEELS_DISTANCE * (float)WHEEL_SEPARATION_MULTIPLIER);
}

static void drive(float left, float right) {          // signed duty per side
  motors[0]->spin(dutyToPwm(left));  motors[2]->spin(dutyToPwm(left));
  motors[1]->spin(dutyToPwm(right)); motors[3]->spin(dutyToPwm(right));
}

static bool runOnce(int n) {
  RunResult& r = runs[n];
  r.linear = (n % 2) == 0;
  const float sign = (n % 4 < 2) ? +1.0f : -1.0f;      // forward/left first, then reverse/right
  const float l = r.linear ? sign : -sign, rr = sign;  // rotation: sides opposite
  r.ran = true;

  for (int i = 0; i < NUM_WHEELS; i++) encoders[i]->getRPM(1.0f);
  int samples = 0;
  const uint32_t t0 = millis();
  uint32_t tick = t0;
  float peak_signed = 0;
  while (millis() - t0 < (uint32_t)TEST_ACC_RECORD_MS && samples < MAX_SAMPLES) {
    const uint32_t now = millis();
    const float k = fminf(1.0f, (float)(now - t0) / TEST_ACC_RAMP_MS);
    drive(l * TEST_PWM_DUTY * k, rr * TEST_PWM_DUTY * k);
    abortIfKey();
    if (!currentOk()) return false;
    if (now - tick >= (uint32_t)TEST_ACC_TICK_MS) {
      const float dt = (now - tick) / 1000.0f;
      tick = now;
      float ls, rs, a[3] = {0}, g[3] = {0};
      sideSpeeds(dt, &ls, &rs);
      if (g_imu.ok()) g_imu.sample(a, g);
      vel[samples] = value(r.linear, ls, rs);
      imu_a[samples] = a[0];
      imu_w[samples] = g[2];
      samples++;
    }
    delay(1);
  }
  drive(0, 0);

  // Distance (m) or angle (rad) travelled while it comes to rest, from the encoders.
  float travelled = 0, v = 0;
  uint32_t tc = millis(), tt = tc;
  while (millis() - tc < (uint32_t)TEST_ACC_COAST_MS) {
    abortIfKey();
    if (millis() - tt >= (uint32_t)TEST_ACC_TICK_MS) {
      const float dt = (millis() - tt) / 1000.0f;
      tt = millis();
      float ls, rs;
      sideSpeeds(dt, &ls, &rs);
      v = value(r.linear, ls, rs);
      travelled += fabsf(v) * dt;
      if (fabsf(v) < 0.01f) break;
    }
    delay(1);
  }
  r.stop = travelled;

  for (int i = 0; i < samples; i++) {
    if (fabsf(vel[i]) > fabsf(peak_signed)) peak_signed = vel[i];
    if (fabsf(imu_a[i]) > r.imu_peak_acc) r.imu_peak_acc = fabsf(imu_a[i]);
    if (fabsf(imu_w[i]) > r.imu_peak_gyro) r.imu_peak_gyro = fabsf(imu_w[i]);
  }
  r.max_vel = fabsf(peak_signed);
  const float dt = TEST_ACC_TICK_MS / 1000.0f;
  for (int i = 2; i < samples; i++) {
    const float acc = fabsf(vel[i] - vel[i - 2]) / (2.0f * dt);   // over two ticks: encoder counts are coarse
    if (acc > r.max_acc) r.max_acc = acc;
    if (r.t90_ms < 0 && fabsf(vel[i]) >= 0.9f * r.max_vel) r.t90_ms = (float)(i + 1) * TEST_ACC_TICK_MS;
  }
  return true;
}

static void report(int n) {
  const RunResult& r = runs[n];
  if (!r.ran) return;
  const char* u = r.linear ? " m/s" : " rad/s";
  say("run ", n, r.linear ? (n % 4 < 2 ? " forward " : " reverse ") : (n % 4 < 2 ? " spin L  " : " spin R  "),
      "max vel ", r.max_vel, u, "  max acc ", r.max_acc, r.linear ? " m/s^2" : " rad/s^2",
      "  90% in ", r.t90_ms, " ms (incl. ", (int)TEST_ACC_RAMP_MS, " ms ramp)  stop ", r.stop, r.linear ? " m" : " rad");
  if (r.linear) say("  IMU peak ", r.imu_peak_acc, " m/s^2");
  else say("  IMU gyro peak ", r.imu_peak_gyro, " rad/s");
  sayln("");
}

void setup() {
  beginOutputsOff();
  beginMonitor();
  beginI2c();
  g_ina.begin(INA_ADDR, INA_SHUNT_OHMS);
  g_imu.begin(IMU_ADDR, I2C_CLOCK_HZ);
  beginEncoders();

  sayln("=== MockBOTQ test_acc ===");
  sayln("duty ", (float)TEST_PWM_DUTY, ", ", (int)TEST_ACC_RUNS, " runs of ", (int)TEST_ACC_RECORD_MS, " ms");
  sayln(g_ina.ok() ? "INA237 found: stops at OVERCURRENT_A" : "!! INA237 NOT found: current is NOT being watched");
  sayln(g_imu.ok() ? "IMU found" : "!! IMU not found: IMU columns will read 0");
  countdown("test_acc: the robot WILL MOVE. Floor clear 0.5 m ahead and behind, room to spin.");

  bool completed = true;
  for (int n = 0; n < TEST_ACC_RUNS && completed; n++) {
    completed = runOnce(n);
    report(n);
    delay(1500);
  }
  stopAll();

  float lin = 1e9f, ang = 1e9f, acc = 1e9f, stoplin = 0;
  for (int n = 0; n < TEST_ACC_RUNS; n++) {
    const RunResult& r = runs[n];
    if (!r.ran || r.max_vel <= 0) continue;
    if (r.linear) { lin = fminf(lin, r.max_vel); stoplin = fmaxf(stoplin, r.stop); }
    else ang = fminf(ang, r.max_vel);
    // wheel angular acceleration: linear runs a / R; rotation runs alpha * (track / 2) / R
    const float lever = r.linear ? 1.0f : 0.5f * (float)LR_WHEELS_DISTANCE * (float)WHEEL_SEPARATION_MULTIPLIER;
    acc = fminf(acc, r.max_acc * lever / wheelRadius());
  }
  sayln("\n=== summary (", completed ? "all runs finished" : "STOPPED EARLY, numbers are partial", ") ===");
  sayln("Measured at duty ", (float)TEST_PWM_DUTY, ". Scale up for MAX_DUTY only after checking the current.");
  if (lin < 1e8f) sayln("slowest linear max   ", lin, " m/s   (MAX_LINEAR_VEL is ", (float)MAX_LINEAR_VEL, ")");
  if (ang < 1e8f) sayln("slowest rotation max ", ang, " rad/s (MAX_ANGULAR_VEL is ", (float)MAX_ANGULAR_VEL, ")");
  if (lin < 1e8f) sayln("longest linear stop   ", stoplin, " m");
  if (acc < 1e8f) sayln("lowest wheel accel    ", acc, " rad/s^2 (MAX_WHEEL_ACCEL is ", (float)MAX_WHEEL_ACCEL, ")");
  sayln("Rotation check: if the IMU gyro peak is well below the wheel rad/s, raise WHEEL_SEPARATION_MULTIPLIER;");
  sayln("if it is above, lower it (skid-steer wheels slip, so it is usually above 1).");
  halt("test_acc finished, motors off");
}

void loop() {}
