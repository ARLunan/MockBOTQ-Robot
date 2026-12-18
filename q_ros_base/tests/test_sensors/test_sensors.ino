// test_sensors - check every sensor on the MCU, with the motors held off. Modelled on
// linorobot2_hardware/test_sensors. Safe to run with motor power connected: no motor pin is driven.
//
//   1. I2C scan: is anything at IMU_ADDR (ICM-20948) and INA_ADDR (INA237)?
//   2. IMU at rest: accel magnitude near 9.81 m/s^2, gyro near zero
//   3. INA237: battery voltage and current
//   4. HC-SR04: range, and whether the obstacle stop (STOP_DISTANCE_M) would trigger
//   5. Encoders: turn each wheel BY HAND forward; its count must go up
// After the summary it prints one line per TEST_SENSOR_PRINT_MS until you type a character.
#include "test_common.h"

static bool waitForLevel(int level, uint32_t timeout_us) {
  const uint32_t t0 = micros();
  while (digitalRead(HC05_Echo) != level) {
    if (micros() - t0 > timeout_us) return false;
  }
  return true;
}

// One HC-SR04 ping, same timing as the robot sketch. Returns metres, 4.5 = nothing in range,
// -1 = no echo pulse at all (not wired or dead).
static float ping() {
  if (digitalRead(HC05_Echo) == HIGH) return -1.0f;
  digitalWrite(HC05_Trig, LOW);
  delayMicroseconds(3);
  digitalWrite(HC05_Trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(HC05_Trig, LOW);
  if (!waitForLevel(HIGH, US_ECHO_START_TIMEOUT_US)) return -1.0f;
  const uint32_t t0 = micros();
  const bool ended = waitForLevel(LOW, US_ECHO_MAX_US);
  return ended ? (micros() - t0) * 0.0001715f : 4.5f;
}

static bool g_pass_all = true;
static void result(const char* name, bool ok, bool required = true) {
  say(ok ? "  PASS  " : (required ? "  FAIL  " : "  WARN  "), name, "\n");
  if (!ok && required) g_pass_all = false;
}

static int scanI2c(bool* sawImu, bool* sawIna) {
  int n = 0;
  say("I2C devices at ", (int)(I2C_CLOCK_HZ / 1000), " kHz:");
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Monitor.print(" 0x");
      Monitor.print(a, HEX);
      n++;
      if (a == IMU_ADDR) *sawImu = true;
      if (a == INA_ADDR) *sawIna = true;
    }
  }
  sayln(n ? "" : " none");
  return n;
}

static void checkImu() {
  if (!g_imu.begin(IMU_ADDR, I2C_CLOCK_HZ)) { result("IMU ICM-20948 starts", false); return; }
  result("IMU ICM-20948 starts", true);
  float a[3], g[3], am = 0, gm = 0;
  const int N = 50;
  for (int i = 0; i < N; i++) {
    if (!g_imu.sample(a, g)) { result("IMU samples", false); return; }
    am += sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    gm += sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
    delay(20);
  }
  am /= N; gm /= N;
  say("  IMU at rest: |accel| ", am, " m/s^2, |gyro| ", gm, " rad/s (hold the robot still)\n");
  result("accel magnitude near 9.81", fabsf(am - 9.80665f) < TEST_IMU_G_TOLERANCE);
  result("gyro near zero", gm < TEST_IMU_GYRO_TOLERANCE);
}

static void checkIna() {
  if (!g_ina.begin(INA_ADDR, INA_SHUNT_OHMS)) { result("INA237 starts", false); return; }
  float a = NAN, v = NAN;
  delay(50);
  const bool got = g_ina.sample(&a, &v);
  result("INA237 starts and samples", got);
  if (!got) return;
  say("  battery ", v, " V, current ", a, " A (motors are off, expect about 0)\n");
  result("voltage between 5 V and the battery maximum", v > 5.0f && v < BATTERY_MAX_V + 1.0f);
  result("battery above the low-voltage cutoff", v > BATTERY_MIN_V, false);
  result("current reads near zero with the motors off", fabsf(a) < 0.5f, false);
}

static void checkUltrasonic() {
  float best = -1.0f;
  int good = 0;
  for (int i = 0; i < 10; i++) {
    const float d = ping();
    if (d >= 0) { good++; best = d; }
    delay(US_PING_PERIOD_MS);
  }
  say("  HC-SR04: ", good, "/10 pings answered, last range ", best, " m\n");
  result("HC-SR04 answers", good >= 8);
  say("  Hold a hand about 10 cm in front: it should read ", (float)STOP_DISTANCE_M, " m or less to stop the robot.\n");
}

void setup() {
  beginOutputsOff();                       // motor pins low, and nothing in this test drives them
  pinMode(HC05_Trig, OUTPUT);
  digitalWrite(HC05_Trig, LOW);
  pinMode(HC05_Echo, INPUT);
  beginMonitor();
  beginI2c();
  beginEncoders();

  sayln("=== MockBOTQ test_sensors ===");
  bool sawImu = false, sawIna = false;
  scanI2c(&sawImu, &sawIna);
  result("IMU seen on the bus at IMU_ADDR", sawImu);
  result("INA237 seen on the bus at INA_ADDR", sawIna);
  if (sawImu) checkImu();
  if (sawIna) checkIna();
  checkUltrasonic();
  sayln(g_pass_all ? "\nAll required checks passed." : "\nSome checks FAILED, see above.");
  sayln("Now turn each wheel by hand, forward: its count must rise. Type any character to stop.\n");
  sayln("(forward = top of the wheel moves towards the front)");
}

void loop() {
  static uint32_t last = 0;
  if (keyPressed()) halt("test_sensors finished");
  if (millis() - last < (uint32_t)TEST_SENSOR_PRINT_MS) { delay(5); return; }
  last = millis();
  float a[3] = {0}, g[3] = {0};
  const bool imu = g_imu.ok() && g_imu.sample(a, g);
  float amps = NAN, volts = NAN;
  const bool ina = g_ina.ok() && g_ina.sample(&amps, &volts);
  const float d = ping();
  say("ticks FL ", motor1_encoder.read(), " FR ", motor2_encoder.read(), " RL ", motor3_encoder.read(),
      " RR ", motor4_encoder.read(), " | range ");
  if (d < 0) say("none"); else say(d, " m", d < STOP_DISTANCE_M ? " STOP" : "");
  if (ina) say(" | ", volts, " V ", amps, " A");
  if (imu) say(" | accel ", a[0], ' ', a[1], ' ', a[2], " gyro ", g[0], ' ', g[1], ' ', g[2]);
  sayln("");
}
