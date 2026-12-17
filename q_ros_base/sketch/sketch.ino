// sketch.ino - MockBOTQ base controller, VENTUNO Q STM32H5 side
//
//   subscribes  /mcu/cmd        std_msgs/Float64MultiArray  [left rad/s, right rad/s, enable]
//                               enable: 0 = stop, 1 = drive, 2 = reset the overcurrent latch
//   publishes   /mcu/telemetry  std_msgs/Float64MultiArray  50 Hz, 16 values:
//     0 seq   1 millis   2..5 ticks FL FR RL RR   6..8 accel m/s^2   9..11 gyro rad/s
//     12 range m   13 battery V   14 flags (see FLAG_* below)   15 current A
//
// Everything travels in two small messages because one RouterBridge RPC message is
// limited to 256 bytes (a sensor_msgs/Imu would not fit). The Python nodes on the Linux
// side turn this into Odometry, Imu, Range, JointState and BatteryState.
//
// Three threads:
//   - controlThread, 100 Hz: command watchdog, safety stops, encoder speed, PID, PWM.
//     It never talks to the Bridge or I2C, so neither can hang it with the motors running.
//   - i2cThread: the only user of Wire (INA237 at 100 Hz, IMU at 50 Hz).
//   - loop(): ultrasonic, battery, publishing, link supervision.
//
// LED_BUILTIN (active low):
//   fast blink (5 Hz)        waiting for arduino_proxy
//   3 quick flashes, pause   proxy reachable but topic registration failed
//   short blip every 2 s     running, wheels commanded to stop
//   solid on                 running, a non-zero wheel command is being applied
//
// The ros2ino::Node must be a *static* object: it leaves its slot arrays uninitialized.

#include <Arduino_RouterBridge_ROS.h>
#include <zephyr/kernel.h>
#include <math.h>
#include "milestone.h"
#include "mockbotq_config.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "kinematics.h"
#include "icm20948.h"
#include "ina237.h"

#if MILESTONE < 1 || MILESTONE > 4
#error "MILESTONE must be 1, 2, 3 or 4 (see milestone.h)"
#endif

// What is real at each milestone. Everything else comes from mockbotq_config.h.
#define USE_REAL_ENCODERS (MILESTONE >= 2)
#define USE_ULTRASONIC    (MILESTONE >= 2)   // fail safe: no answer = forward motion blocked
#define USE_REAL_IMU      (MILESTONE >= 3)
#define USE_INA237        (MILESTONE >= 3)   // current + battery voltage; fake before that
#define USE_REAL_MOTORS   (MILESTONE >= 4)

// ---------------------------------------------------------------- hardware objects
// Order everywhere: FL(M1), FR(M2), RL(M3), RR(M4)
static constexpr int NUM_WHEELS = 4;

Encoder motor1_encoder(MOTOR1_ENCODER_A, MOTOR1_ENCODER_B, COUNTS_PER_REV1, MOTOR1_ENCODER_INV);
Encoder motor2_encoder(MOTOR2_ENCODER_A, MOTOR2_ENCODER_B, COUNTS_PER_REV2, MOTOR2_ENCODER_INV);
Encoder motor3_encoder(MOTOR3_ENCODER_A, MOTOR3_ENCODER_B, COUNTS_PER_REV3, MOTOR3_ENCODER_INV);
Encoder motor4_encoder(MOTOR4_ENCODER_A, MOTOR4_ENCODER_B, COUNTS_PER_REV4, MOTOR4_ENCODER_INV);

Motor motor1_controller(MOTOR1_INV, MOTOR1_PWM, MOTOR1_IN_A);
Motor motor2_controller(MOTOR2_INV, MOTOR2_PWM, MOTOR2_IN_A);
Motor motor3_controller(MOTOR3_INV, MOTOR3_PWM, MOTOR3_IN_A);
Motor motor4_controller(MOTOR4_INV, MOTOR4_PWM, MOTOR4_IN_A);

PID motor1_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
PID motor2_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
PID motor3_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
PID motor4_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);

Kinematics kinematics(
    Kinematics::LINO_BASE,
    MOTOR_MAX_RPM,
    MAX_RPM_RATIO,
    MOTOR_OPERATING_VOLTAGE,
    MOTOR_POWER_MAX_VOLTAGE,
    WHEEL_DIAMETER,
    LR_WHEELS_DISTANCE
);

static Encoder *const encoders[NUM_WHEELS] = {
  &motor1_encoder, &motor2_encoder, &motor3_encoder, &motor4_encoder};
static Motor *const motors[NUM_WHEELS] = {
  &motor1_controller, &motor2_controller, &motor3_controller, &motor4_controller};
static PID *const pids[NUM_WHEELS] = {&motor1_pid, &motor2_pid, &motor3_pid, &motor4_pid};

// Catch a pin assigned twice at compile time.
constexpr bool pinsAreUnique() {
  int p[] = {MOTOR1_PWM, MOTOR2_PWM, MOTOR3_PWM, MOTOR4_PWM,
             MOTOR1_IN_A, MOTOR2_IN_A, MOTOR3_IN_A, MOTOR4_IN_A,
             MOTOR1_ENCODER_A, MOTOR2_ENCODER_A, MOTOR3_ENCODER_A, MOTOR4_ENCODER_A,
             MOTOR1_ENCODER_B, MOTOR2_ENCODER_B, MOTOR3_ENCODER_B, MOTOR4_ENCODER_B,
             HC05_Trig, HC05_Echo};
  const int n = sizeof(p) / sizeof(p[0]);
  for (int i = 0; i < n; i++)
    for (int j = i + 1; j < n; j++)
      if (p[i] == p[j]) return false;
  return true;
}
static_assert(pinsAreUnique(), "mockbotq_config.h: the same pin is assigned to two things");

enum : uint32_t {
  FLAG_IMU_OK      = 1 << 0,
  FLAG_RANGE_OK    = 1 << 1,
  FLAG_OBSTACLE    = 1 << 2,   // forward motion is blocked
  FLAG_CMD_TIMEOUT = 1 << 3,   // no /mcu/cmd within CMD_TIMEOUT_MS
  FLAG_LOW_BATTERY = 1 << 4,
  FLAG_MOTOR_FAULT = 1 << 5,   // a wheel stalled; latched until a reset command
  FLAG_BATT_VALID  = 1 << 6,
  FLAG_CURRENT_OK  = 1 << 7,
  FLAG_MILESTONE_SHIFT = 8,    // bits 8..10 = MILESTONE
  FLAG_OVERCURRENT = 1 << 11,  // tripped at OVERCURRENT_A; latched until a reset command
};

// ---------------------------------------------------------------- shared state
// Written and read from different threads; multi-field access goes through Lock.
struct Lock {
  Lock()  { k_sched_lock(); }
  ~Lock() { k_sched_unlock(); }
};

struct Command {
  float left = 0, right = 0;
  bool enable = false;
  uint32_t stamp = 0;      // millis() of the last valid message
  bool ever = false;
};
static Command g_cmd;

static volatile bool     g_obstacle = USE_ULTRASONIC;   // blocked until the sensor says clear
static volatile bool     g_low_battery = false;
static volatile bool     g_motor_fault = false;
static volatile bool     g_cmd_timeout = true;
static volatile bool     g_moving = false;
static volatile bool     g_overcurrent = false;
static volatile bool     g_clear_request = false;
static volatile float    g_current_a = 0.0f;
static volatile uint32_t g_current_stamp = 0;
static volatile bool     g_current_valid = false;
static volatile float    g_ina_volts = 0.0f;

static float g_accel[3], g_gyro[3];
static float g_range_m = -1.0f;
static bool  g_range_ok = false;
static float g_battery_v = 0.0f;
static Icm20948 g_imu;
static Ina237 g_ina;

static bool currentFresh() {
  return g_current_valid && millis() - g_current_stamp <= CURRENT_STALE_MS;
}

// ---------------------------------------------------------------- motors
static void motorsOff() {
  for (int i = 0; i < NUM_WHEELS; i++) {
#if USE_REAL_MOTORS
    motors[i]->spin(0);
#else
    motors[i]->begin();   // milestones 1-3: pins stay low, the LED stands in for the motors
#endif
  }
}

// ---------------------------------------------------------------- encoders
#if USE_REAL_ENCODERS
static void encoder1Isr() { motor1_encoder.update(); }
static void encoder2Isr() { motor2_encoder.update(); }
static void encoder3Isr() { motor3_encoder.update(); }
static void encoder4Isr() { motor4_encoder.update(); }

static void encodersBegin() {
  motor1_encoder.begin(encoder1Isr);
  motor2_encoder.begin(encoder2Isr);
  motor3_encoder.begin(encoder3Isr);
  motor4_encoder.begin(encoder4Isr);
}
#endif

// ---------------------------------------------------------------- control
static float approach(float current, float target, float step) {
  if (target == 0.0f) return 0.0f;                  // stopping is immediate
  if (target > current + step) return current + step;
  if (target < current - step) return current - step;
  return target;
}

static void controlStep(float dt) {
  static float setpoint[2] = {0, 0};               // left, right, rad/s
  static uint32_t stall_ms[NUM_WHEELS] = {0};
  static uint32_t over_ms = 0;

#if !USE_INA237
  // Fake current, proportional to the wheel speeds, so the trip can be tested with no hardware.
  g_current_a = 0.3f * (fabsf(setpoint[0]) + fabsf(setpoint[1]));
  g_current_stamp = millis();
  g_current_valid = true;
#endif
  const bool current_ok = currentFresh();
  const float amps = fabsf(g_current_a);
  over_ms = (current_ok && amps >= OVERCURRENT_A) ? over_ms + CONTROL_PERIOD_MS : 0;
  if (over_ms >= OVERCURRENT_MS) g_overcurrent = true;
  if (g_clear_request) {
    g_clear_request = false;
    if (current_ok && amps < OVERCURRENT_CLEAR_A) {
      g_overcurrent = false;
      g_motor_fault = false;
    }
  }
#if USE_REAL_MOTORS
  const bool current_allows = current_ok && !g_overcurrent;   // no reading = no driving
#else
  const bool current_allows = !g_overcurrent;
#endif

  Command c;
  {
    Lock lock;
    c = g_cmd;
  }
  const bool fresh = c.ever && (millis() - c.stamp) <= CMD_TIMEOUT_MS;
  g_cmd_timeout = !fresh;

  float left = 0, right = 0;
  if (fresh && c.enable && current_allows && !g_low_battery && !g_motor_fault) {
    left = c.left;
    right = c.right;
  }

  // Obstacle: remove the forward part of the command, keep turning and reversing.
  if (g_obstacle && left + right > 0) {
    float forward = 0.5f * (left + right);
    left -= forward;
    right -= forward;
  }

  if (fabsf(left) < 0.05f) left = 0;
  if (fabsf(right) < 0.05f) right = 0;
  g_moving = left != 0 || right != 0;

  const float step = MAX_WHEEL_ACCEL * dt;
  setpoint[0] = approach(setpoint[0], left, step);
  setpoint[1] = approach(setpoint[1], right, step);

  for (int i = 0; i < NUM_WHEELS; i++) {
    const float target = setpoint[i & 1];           // even = left, odd = right

#if !USE_REAL_ENCODERS
    // Fake encoders: each wheel turns at exactly the commanded speed.
    static float fake[NUM_WHEELS] = {0};
    fake[i] += target * dt * encoders[i]->countsPerRev() / (2.0f * (float)M_PI);
    int32_t whole = (int32_t)fake[i];
    fake[i] -= whole;
    encoders[i]->add(whole);
#endif

    const float rpm = encoders[i]->getRPM(dt);

#if USE_REAL_MOTORS
    if (target == 0.0f || g_motor_fault) {
      pids[i]->reset();
      stall_ms[i] = 0;
      motors[i]->spin(0);
      continue;
    }

    int pwm = (int)lroundf(pids[i]->compute(Kinematics::toRPM(target), rpm));
    if (pwm * target < 0) pwm = 0;                  // never plug-reverse to slow down
    motors[i]->spin(pwm);

    float needed = 0.3f * fabsf(target);
    if (needed > STALL_MIN_SPEED) needed = STALL_MIN_SPEED;
    const float along = (target > 0 ? rpm : -rpm) / Kinematics::toRPM(1.0f);   // rad/s
    const bool pushing = abs(pwm) > STALL_MIN_DUTY * PWM_MAX;
    stall_ms[i] = (pushing && along < needed) ? stall_ms[i] + CONTROL_PERIOD_MS : 0;
    if (stall_ms[i] >= STALL_TIMEOUT_MS) {
      g_motor_fault = true;
      motorsOff();
    }
#else
    (void)target; (void)rpm; (void)stall_ms;
#endif
  }
}

K_THREAD_STACK_DEFINE(g_control_stack, 4096);
static struct k_thread g_control_thread;

static void controlThread(void *, void *, void *) {
  int64_t next = k_uptime_get();
  for (;;) {
    controlStep(CONTROL_PERIOD_MS / 1000.0f);
    next += CONTROL_PERIOD_MS;
    int64_t wait = next - k_uptime_get();
    if (wait < 1) { wait = 1; next = k_uptime_get() + 1; }
    k_msleep((int32_t)wait);
  }
}

// ---------------------------------------------------------------- ultrasonic
#if USE_ULTRASONIC
static bool waitForLevel(int level, uint32_t timeout_us) {
  const uint32_t t0 = micros();
  while (digitalRead(HC05_Echo) != level) {
    if (micros() - t0 > timeout_us) return false;
  }
  return true;
}

static void ultrasonicStep() {
  static uint32_t last = 0;
  static int silent = 0, near_count = 0, clear_count = 0;
  if (millis() - last < US_PING_PERIOD_MS) return;                 // HC-SR04 wants >= 60 ms between pings
  last = millis();

  if (digitalRead(HC05_Echo) == HIGH) {           // previous no-target pulse still running
    if (++silent > 8) { g_range_ok = false; g_obstacle = true; }
    return;
  }
  digitalWrite(HC05_Trig, LOW);
  delayMicroseconds(3);
  digitalWrite(HC05_Trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(HC05_Trig, LOW);

  if (!waitForLevel(HIGH, US_ECHO_START_TIMEOUT_US)) {                  // no echo pulse at all: not wired / dead
    if (++silent >= 3) { g_range_ok = false; g_range_m = -1.0f; g_obstacle = true; }
    return;
  }
  silent = 0;
  const uint32_t t0 = micros();
  const bool ended = waitForLevel(LOW, US_ECHO_MAX_US);
  const float d = ended ? (micros() - t0) * 0.0001715f : 4.5f;   // 4.5 = nothing in range

  g_range_ok = true;
  g_range_m = d;
  if (d < STOP_DISTANCE_M) {
    clear_count = 0;
    if (++near_count >= 2) g_obstacle = true;       // two in a row, to reject glitches
  } else {
    near_count = 0;
    if (d > CLEAR_DISTANCE_M) {
      if (++clear_count >= 3) g_obstacle = false;
    } else {
      clear_count = 0;
    }
  }
}
#endif

// ---------------------------------------------------------------- battery
// Voltage is the INA237's bus voltage.
static void batteryStep() {
  static uint32_t last = 0, low_since = 0;
  if (millis() - last < 200) return;
  last = millis();
  float v = 0.0f;
#if USE_INA237
  if (g_ina.ok() && currentFresh()) v = g_ina_volts;
#endif
#if MILESTONE == 1
  v = 12.0f;                                        // fake
#endif
  if (v == 0.0f) return;
  g_battery_v = g_battery_v == 0.0f ? v : g_battery_v + 0.2f * (v - g_battery_v);
  if (g_battery_v >= BATTERY_MIN_V) { low_since = 0; return; }
  if (low_since == 0) low_since = millis();
  if (millis() - low_since > LOW_BATTERY_MS) g_low_battery = true;   // latched until reset
}

// ---------------------------------------------------------------- I2C: INA237 + IMU
#if USE_REAL_IMU || USE_INA237
K_THREAD_STACK_DEFINE(g_i2c_stack, 4096);
static struct k_thread g_i2c_thread;

static void i2cThread(void *, void *, void *) {
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
  uint32_t last_imu = 0, imu_retry = 0, ina_retry = 0;
  bool first = true;
  for (;;) {
    const uint32_t now = millis();
#if USE_INA237
    if (g_ina.ok()) {
      float amps, volts;
      if (g_ina.sample(&amps, &volts)) {
        g_current_a = amps;
        g_ina_volts = volts;
        g_current_stamp = millis();
        g_current_valid = true;
      }
    } else if (first || now - ina_retry > 2000) {
      ina_retry = now;
      g_ina.begin(INA_ADDR, INA_SHUNT_OHMS);
    }
#endif
#if USE_REAL_IMU
    if (g_imu.ok()) {
      if (now - last_imu >= (uint32_t)PUBLISH_PERIOD_MS) {
        last_imu = now;
        float a[3], g[3];
        if (g_imu.sample(a, g)) {
          Lock lock;
          for (int i = 0; i < 3; i++) { g_accel[i] = a[i]; g_gyro[i] = g[i]; }
        }
      }
    } else if (first || now - imu_retry > 2000) {
      imu_retry = now;
      g_imu.begin(IMU_ADDR, I2C_CLOCK_HZ);
    }
#endif
    first = false;
    k_msleep(CONTROL_PERIOD_MS);
  }
}
#endif

// ---------------------------------------------------------------- ROS
static uint32_t currentFlags() {
  uint32_t f = (uint32_t)MILESTONE << FLAG_MILESTONE_SHIFT;
#if USE_REAL_IMU
  if (g_imu.ok()) f |= FLAG_IMU_OK;
#else
  f |= FLAG_IMU_OK;
#endif
  if (g_range_ok) f |= FLAG_RANGE_OK;
  if (g_obstacle) f |= FLAG_OBSTACLE;
  if (g_cmd_timeout) f |= FLAG_CMD_TIMEOUT;
  if (g_low_battery) f |= FLAG_LOW_BATTERY;
  if (g_motor_fault) f |= FLAG_MOTOR_FAULT;
  if (g_battery_v > 0.0f) f |= FLAG_BATT_VALID;
  if (currentFresh()) f |= FLAG_CURRENT_OK;
  if (g_overcurrent) f |= FLAG_OVERCURRENT;
  return f;
}

// Called by the library each time the publish timer fires; fills the message.
static void fillTelemetry(std_msgs::msg::Float64MultiArray *msg, void *) {
  static uint32_t seq = 0;
  msg->layout.data_offset = 0;
  msg->data.resize(16);
  double *d = msg->data.data();
  d[0] = seq++;
  d[1] = millis();
  for (int i = 0; i < NUM_WHEELS; i++) d[2 + i] = encoders[i]->read();
  for (int i = 0; i < 3; i++) { d[6 + i] = (double)g_accel[i]; d[9 + i] = (double)g_gyro[i]; }
  d[12] = (double)g_range_m;
  d[13] = (double)g_battery_v;
  d[14] = currentFlags();
  d[15] = (double)g_current_a;
}

// Runs on the Bridge's update thread. Only stores the command.
static void onCommand(std_msgs::msg::Float64MultiArray *msg, void *) {
  if (msg->data.size() != 3) return;
  double l = msg->data[0], r = msg->data[1];
  if (!isfinite(l) || !isfinite(r)) return;
  const double limit = (double)kinematics.getMaxWheelSpeed();
  if (l > limit) l = limit;
  if (l < -limit) l = -limit;
  if (r > limit) r = limit;
  if (r < -limit) r = -limit;
  Lock lock;
  g_cmd.left = (float)l;
  g_cmd.right = (float)r;
  g_cmd.enable = msg->data[2] > 0.5 && msg->data[2] < 1.5;
  if (msg->data[2] > 1.5) g_clear_request = true;
  g_cmd.stamp = millis();
  g_cmd.ever = true;
}

class BaseNode : public ros2ino::Node {
public:
  BaseNode() : Node("mockbotq_base") {}

  // Safe to call again until it returns true.
  bool begin() {
    if (pub_ == nullptr) {
      pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/mcu/telemetry");
      if (pub_ == nullptr) return false;
      // the library fires when elapsed > interval, hence the -1
      this->create_wall_timer(PUBLISH_PERIOD_MS - 1, (ros2ino::CallBack)fillTelemetry,
                              nullptr, pub_);
    }
    if (sub_ == nullptr) {
      sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
          "/mcu/cmd", (ros2ino::CallBack)onCommand, nullptr);
      if (sub_ == nullptr) return false;
    }
    return true;
  }

private:
  ros2ino::Publisher<std_msgs::msg::Float64MultiArray> *pub_ = nullptr;
  ros2ino::Subscriber<std_msgs::msg::Float64MultiArray> *sub_ = nullptr;
};

static void flashLed(int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(LED_BUILTIN, LOW);
    delay(120);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(180);
  }
}

static void waitForProxy() {
  bool on = false;
  while (!ros2ino::available()) {
    on = !on;
    digitalWrite(LED_BUILTIN, on ? LOW : HIGH);
    delay(200);
  }
  digitalWrite(LED_BUILTIN, HIGH);
}

// The library cannot re-register with a restarted proxy, so we start over.
[[noreturn]] static void resetWhenProxyReturns() {
  Serial.println("Link to ROS lost; motors off, waiting for arduino_proxy");
  waitForProxy();
  motorsOff();
  delay(200);
  NVIC_SystemReset();
  for (;;) {}
}

void setup() {
  // First thing, before anything that can block: every motor output low.
  for (int i = 0; i < NUM_WHEELS; i++) motors[i]->begin();
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  analogWriteResolution(PWM_BITS);
#if USE_REAL_ENCODERS
  encodersBegin();
#endif
#if USE_ULTRASONIC
  pinMode(HC05_Trig, OUTPUT);
  digitalWrite(HC05_Trig, LOW);
  pinMode(HC05_Echo, INPUT);
#endif
#if !USE_REAL_IMU
  g_accel[2] = 9.80665f;           // fake IMU: level and still
#endif
#if USE_REAL_IMU || USE_INA237
  k_thread_create(&g_i2c_thread, g_i2c_stack, K_THREAD_STACK_SIZEOF(g_i2c_stack),
                  i2cThread, NULL, NULL, NULL, K_PRIO_PREEMPT(3), K_FP_REGS, K_NO_WAIT);
#endif

  k_thread_create(&g_control_thread, g_control_stack, K_THREAD_STACK_SIZEOF(g_control_stack),
                  controlThread, NULL, NULL, NULL, K_PRIO_PREEMPT(2), K_FP_REGS, K_NO_WAIT);

  Bridge.begin();
  Serial.begin(115200);
  waitForProxy();
}

void loop() {
  static BaseNode node;            // static: zero-initialized, as the library requires
  static bool registered = false;
  static uint32_t registered_at = 0;

  if (!registered) {
    registered = node.begin();
    if (!registered) {
      Serial.println("Topic registration failed; retrying");
      flashLed(3);
      delay(1500);
      return;
    }
    registered_at = millis();
    Serial.print("MockBOTQ base running, milestone ");
    Serial.println(MILESTONE);
  }

#if USE_ULTRASONIC
  ultrasonicStep();
#endif
  batteryStep();
  ros2ino::spin(&node);

  // base_controller sends /mcu/cmd at 20 Hz even when idle, so it doubles as a heartbeat.
  Command c;
  {
    Lock lock;
    c = g_cmd;
  }
  const uint32_t now = millis();
  if (c.ever ? (int32_t)(now - c.stamp) > (int32_t)LINK_LOST_MS
             : now - registered_at > FIRST_CMD_TIMEOUT_MS) {
    resetWhenProxyReturns();
  }

  const bool moving = g_moving;
  digitalWrite(LED_BUILTIN, (moving || now % 2000 < 80) ? LOW : HIGH);

#if MILESTONE <= 2
  static uint32_t last_print = 0;
  if (now - last_print > 1000) {
    last_print = now;
    Serial.print("cmd L/R ");  Serial.print(c.left);  Serial.print(" / "); Serial.print(c.right);
    Serial.print("  ticks FL FR RL RR ");
    for (int i = 0; i < NUM_WHEELS; i++) { Serial.print((long)encoders[i]->read()); Serial.print(' '); }
    Serial.print(" range "); Serial.println(g_range_m);
  }
#endif
  k_msleep(1);
}
