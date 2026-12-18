// test_motors - spin each motor on its own, forward then reverse, and check it against its encoder.
// Modelled on linorobot2_hardware/test_motors. Run it with the wheels OFF THE GROUND.
//
// For every motor it reports:
//   - encoder counts forward / reverse (forward must be positive, reverse negative)
//   - whether another wheel's encoder moved too (encoders wired to the wrong motor)
//   - peak RPM and m/s at TEST_PWM_DUTY, and an estimate at MAX_DUTY
//   - how far the wheel coasts after the power is cut
// Watch the wheel too: forward means the top of the wheel moves towards the front of the robot.
//   wheel turns the wrong way             -> flip MOTORn_INV
//   right way but the counts are negative -> flip MOTORn_ENCODER_INV   (fix MOTORn_INV first)
//
// Safety: stops at OVERCURRENT_A (INA237), when a driven wheel gives no counts for 1 s, or when
// any character is typed in the monitor.
#include "test_common.h"

Kinematics kinematics(Kinematics::LINO_BASE, MOTOR_MAX_RPM, MAX_RPM_RATIO, MOTOR_OPERATING_VOLTAGE,
                      MOTOR_POWER_MAX_VOLTAGE, WHEEL_DIAMETER, LR_WHEELS_DISTANCE);

struct MotorResult {
  bool ran = false, ok_current = true, no_counts = false;
  int32_t fwd[NUM_WHEELS] = {0}, rev[NUM_WHEELS] = {0};
  float peak_fwd = 0, peak_rev = 0, coast_m = 0;
};
static MotorResult result[NUM_WHEELS];
static const char* const WHEEL[NUM_WHEELS] = {"FL", "FR", "RL", "RR"};

// Drive motor m at a signed duty. delta[] gets every wheel's encoder change, *peak the signed
// peak RPM of wheel m. Returns false if it stopped early (current, no counts).
static bool drive(int m, float duty, int32_t delta[NUM_WHEELS], float* peak, MotorResult* r) {
  int32_t start[NUM_WHEELS];
  for (int i = 0; i < NUM_WHEELS; i++) { start[i] = encoders[i]->read(); encoders[i]->getRPM(1.0f); }
  *peak = 0;
  const float effective = fminf(fabsf(duty), (float)MAX_DUTY);
  const uint32_t t0 = millis();
  uint32_t tick = t0, printed = t0;
  bool good = true;
  while (millis() - t0 < (uint32_t)TEST_RUN_MS) {
    const uint32_t now = millis();
    const float k = fminf(1.0f, (float)(now - t0) / TEST_RAMP_MS);
    motors[m]->spin(dutyToPwm(duty * k));
    abortIfKey();
    if (!currentOk()) { r->ok_current = false; good = false; break; }
    if (now - tick >= 20) {
      const float dt = (now - tick) / 1000.0f;
      tick = now;
      float rpm[NUM_WHEELS];
      for (int i = 0; i < NUM_WHEELS; i++) rpm[i] = encoders[i]->getRPM(dt);
      if (fabsf(rpm[m]) > fabsf(*peak)) *peak = rpm[m];
      if (now - printed >= 1000) {
        printed = now;
        say("  ", WHEEL[m], " t=", (int)((now - t0) / 1000), "s  RPM");
        for (int i = 0; i < NUM_WHEELS; i++) say(' ', WHEEL[i], '=', rpm[i]);
        sayln("  A=", g_amps);
      }
    }
    if (now - t0 > 1000 && effective >= STALL_MIN_DUTY && encoders[m]->read() == start[m]) {
      stopAll();
      r->no_counts = true;
      good = false;
      break;
    }
    delay(2);
  }
  stopAll();
  for (int i = 0; i < NUM_WHEELS; i++) delta[i] = encoders[i]->read() - start[i];
  return good;
}

// Wait until every encoder has stopped counting (a crossed encoder must not leak into the next
// test); returns how far wheel m rolled, in metres.
static int32_t allCounts() {
  int32_t t = 0;
  for (int i = 0; i < NUM_WHEELS; i++) t += encoders[i]->read();
  return t;
}

static float coast(int m) {
  const int32_t c0 = encoders[m]->read();
  int32_t last = allCounts();
  uint32_t still = millis();
  const uint32_t t0 = millis();
  while (millis() - t0 < 2000 && millis() - still < 150) {
    abortIfKey();
    if (allCounts() != last) { last = allCounts(); still = millis(); }
    delay(5);
  }
  return fabsf((float)(encoders[m]->read() - c0)) / encoders[m]->countsPerRev() * (float)M_PI * WHEEL_DIAMETER;
}

static void testMotor(int m) {
  MotorResult& r = result[m];
  r.ran = true;
  say("\n-- ", WHEEL[m], " (M", m + 1, ") FORWARD, duty ", (float)TEST_PWM_DUTY, "\n");
  const bool fwd_ok = drive(m, +TEST_PWM_DUTY, r.fwd, &r.peak_fwd, &r);
  r.coast_m = coast(m);                 // always let the wheel stop before anything else moves
  delay(1000);
  if (!fwd_ok) return;
  say("-- ", WHEEL[m], " (M", m + 1, ") REVERSE\n");
  drive(m, -TEST_PWM_DUTY, r.rev, &r.peak_rev, &r);
  coast(m);
  delay(1000);
}

static void verdict(int m) {
  const MotorResult& r = result[m];
  say("M", m + 1, " ", WHEEL[m], ": ");
  if (!r.ran) { sayln("not run"); return; }
  if (!r.ok_current) { sayln("STOPPED, current over the limit"); return; }
  if (r.no_counts) {
    say("FAIL its own encoder gave no counts. ");
    bool crossed = false;
    for (int i = 0; i < NUM_WHEELS; i++) {
      if (i != m && abs(r.fwd[i]) > 20) {
        say(WHEEL[i], " encoder counted ", r.fwd[i], " instead: encoders crossed? ");
        crossed = true;
      }
    }
    if (!crossed) say("Check the encoder wiring and power, or the motor is stalled.");
    sayln("");
    return;
  }
  say("counts fwd ", r.fwd[m], " rev ", r.rev[m], "  peak ", r.peak_fwd, " rpm = ",
      rpmToMs(r.peak_fwd), " m/s  coast ", r.coast_m * 100.0f, " cm  ");
  bool fine = true;
  if (r.fwd[m] <= 0 || r.rev[m] >= 0) {
    say("FAIL counts have the wrong sign (flip MOTOR", m + 1, "_ENCODER_INV; check wheel direction first). ");
    fine = false;
  }
  for (int i = 0; i < NUM_WHEELS; i++) {
    if (i == m) continue;
    const int32_t other = abs(r.fwd[i]) + abs(r.rev[i]);
    if (other > 20 + (abs(r.fwd[m]) + abs(r.rev[m])) / 20) {
      say("FAIL ", WHEEL[i], " encoder also counted ", other, " (encoders crossed?). ");
      fine = false;
    }
  }
  if (fine) say("OK");
  sayln("");
}

void setup() {
  beginOutputsOff();
  beginMonitor();
  beginI2c();
  g_ina.begin(INA_ADDR, INA_SHUNT_OHMS);
  beginEncoders();

  sayln("=== MockBOTQ test_motors ===");
  sayln("duty ", (float)TEST_PWM_DUTY, " (cap ", (float)MAX_DUTY, "), ", (int)TEST_RUN_MS, " ms each way, ",
        "wheel diameter ", (float)WHEEL_DIAMETER, " m, ", (float)COUNTS_PER_REV1, " counts/rev");
  sayln("configured max ", kinematics.getMaxRPM(), " rpm = ", rpmToMs(kinematics.getMaxRPM()), " m/s");
  sayln(g_ina.ok() ? "INA237 found: stops at OVERCURRENT_A" : "!! INA237 NOT found: current is NOT being watched");
  countdown("test_motors: each wheel spins alone, forward then reverse. Put the wheels OFF THE GROUND.");

  for (int m = 0; m < NUM_WHEELS; m++) {
    testMotor(m);
    if (!result[m].ok_current) break;      // current over the limit: do not start another motor
  }

  sayln("\n=== summary ===");
  for (int m = 0; m < NUM_WHEELS; m++) verdict(m);
  const float scale = (float)MAX_DUTY / (float)fminf(TEST_PWM_DUTY, MAX_DUTY);
  sayln("Peak speeds scale roughly with duty, so at MAX_DUTY expect about ", scale, " x the peak above.");
  sayln("Compare with the configured max above. Much lower: MOTOR_MAX_RPM or the supply voltage is off.");
  halt("test_motors finished, motors off");
}

void loop() {}
