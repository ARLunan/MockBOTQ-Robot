#pragma once
// mockbotq_config.h - every fixed parameter and hardware designation for MockBOTQ.
//
// This is the only place these values are set. They are read by:
//   - the MCU sketch (#include)                 -> after editing: ./run.sh   (reflashes)
//   - the Python nodes and base.launch.py       -> after editing: ./run.sh --skip-flash
// Keep the form  #define NAME value  on one line: the ROS side parses this file.
//
// MOTOR DRIVER: GENERIC_1_IN_MOTOR_DRIVER, 1 direction pin (IN_A) + 1 PWM (enable) pin.
// DFRobot DRI0039 quad driver.

/*
ROBOT ORIENTATION
         FRONT
    MOTOR1  MOTOR2
    MOTOR3  MOTOR4
         BACK
*/

// ---------------------------------------------------------------- PID, per wheel
// Error is in wheel RPM, output is in PWM counts, evaluated once per control period.
#define K_P 0.6
#define K_I 0.8
#define K_D 0.5

// ---------------------------------------------------------------- motors and wheels
#define MOTOR_MAX_RPM 192                   // motor's max RPM
#define MAX_RPM_RATIO 0.85                  // max RPM allowed = MOTOR_MAX_RPM * MAX_RPM_RATIO
#define MOTOR_OPERATING_VOLTAGE 13          // motor's operating voltage
#define MOTOR_POWER_MAX_VOLTAGE 13.6        // max voltage of the motor's power source (pack full). DRI0039 limit is 13.5
#define MOTOR_POWER_MEASURED_VOLTAGE 13.2   // measured voltage, for your records / calibration
#define COUNTS_PER_REV1 1100                // wheel1 encoder ticks per wheel rev
#define COUNTS_PER_REV2 1100                // wheel2
#define COUNTS_PER_REV3 1100                // wheel3
#define COUNTS_PER_REV4 1100                // wheel4
#define WHEEL_DIAMETER 0.080                // m
#define LR_WHEELS_DISTANCE 0.216            // m, between left and right wheels
#define FR_WHEELS_DISTANCE 0.246            // m, wheelbase (not used by differential kinematics)
#define WHEEL_SEPARATION_MULTIPLIER 1.0     // skid-steer turn calibration, typically 1.2 - 1.8

// ---------------------------------------------------------------- inversion
// ENCODER_INV: ticks must count UP when the wheel rolls the robot forward.
#define MOTOR1_ENCODER_INV false
#define MOTOR2_ENCODER_INV true
#define MOTOR3_ENCODER_INV false
#define MOTOR4_ENCODER_INV true

// MOTOR_INV: false = IN_A HIGH is forward, true = IN_A LOW is forward.
#define MOTOR1_INV true
#define MOTOR2_INV false
#define MOTOR3_INV true
#define MOTOR4_INV false

// ---------------------------------------------------------------- pins
// Encoder A pins use interrupts. On the STM32 no two of them may share a port bit number.
#define MOTOR1_ENCODER_A 14
#define MOTOR1_ENCODER_B 15

#define MOTOR2_ENCODER_A 16
#define MOTOR2_ENCODER_B 17

#define MOTOR3_ENCODER_A 9
#define MOTOR3_ENCODER_B 13

#define MOTOR4_ENCODER_A 0
#define MOTOR4_ENCODER_B 1

#define MOTOR1_PWM 3
#define MOTOR1_IN_A 4

#define MOTOR2_PWM 11
#define MOTOR2_IN_A 12

#define MOTOR3_PWM 5
#define MOTOR3_IN_A 8

#define MOTOR4_PWM 6
#define MOTOR4_IN_A 7

// Ultrasonic. Echo is a 5 V signal: it needs a divider (1k / 2k) before the pin.
#define HC05_Trig 2
#define HC05_Echo 10

// ---------------------------------------------------------------- PWM
#define PWM_BITS 8
#define PWM_MAX ((1 << PWM_BITS) - 1)
#define PWM_MIN (-PWM_MAX)
#define PWM_FREQUENCY 500                   // Hz. Fixed by the VENTUNO Q core; for reference only.
#define MAX_DUTY 0.80                       // PWM cap, fraction of PWM_MAX

// ---------------------------------------------------------------- speed limits
#define MAX_VEL_SCALE 1.0                   // 0 - 1.0, scales both limits below
#define MAX_LINEAR_VEL 0.50                 // m/s
#define MAX_ANGULAR_VEL 2.5                 // rad/s
#define MAX_WHEEL_ACCEL 40.0                // rad/s^2 ramp on wheel targets (stops are not ramped)

// ---------------------------------------------------------------- timing
#define CONTROL_PERIOD_MS 10                // 100 Hz control loop
#define PUBLISH_PERIOD_MS 20                // 50 Hz encoder / IMU telemetry
#define CMD_RATE_HZ 20.0                    // Linux -> MCU command rate
#define CMD_TIMEOUT_MS 300                  // motors stop if no command for this long
#define LINK_LOST_MS 2000                   // then the MCU resets and re-registers
#define FIRST_CMD_TIMEOUT_MS 30000

// ---------------------------------------------------------------- stall detection, per wheel
#define STALL_TIMEOUT_MS 250                // driven but encoder not following -> latched stop
#define STALL_MIN_DUTY 0.30                 // only checked above this fraction of PWM_MAX
#define STALL_MIN_SPEED 0.5                 // rad/s that counts as "following"

// ---------------------------------------------------------------- INA237 (Adafruit 6340)
#define INA_ADDR 0x40
#define INA_SHUNT_OHMS 0.015
#define OVERCURRENT_A 5.5                   // total current trip
#define OVERCURRENT_MS 200                  // must persist this long (start-up inrush)
#define OVERCURRENT_CLEAR_A 1.0             // a reset is refused above this
#define CURRENT_STALE_MS 200                // no reading for this long -> motors off

// ---------------------------------------------------------------- battery, 3S LiPo via INA237
#define BATTERY_MIN_V 10.0                  // 0 %, and the low-voltage cutoff
#define BATTERY_MAX_V 13.6                  // 100 %
#define LOW_BATTERY_MS 3000                 // below BATTERY_MIN_V this long -> latched stop
#define BATTERY_TIMEOUT_S 0.5               // ros2_control: no telemetry for this long -> NaN

// ---------------------------------------------------------------- IMU, ICM-20948
#define IMU_ADDR 0x69
#define I2C_CLOCK_HZ 100000                 // bus is shared with the INA237
#define IMU_CALIBRATION_SAMPLES 150         // gyro bias: 3 s at 50 Hz
#define IMU_CALIBRATION_MAX_SPREAD 0.08     // rad/s

// ---------------------------------------------------------------- ultrasonic, HC-SR04
#define STOP_DISTANCE_M 0.20
#define CLEAR_DISTANCE_M 0.25               // hysteresis
#define US_PING_PERIOD_MS 70                // sensor needs >= 60 ms between pings
#define US_ECHO_START_TIMEOUT_US 5000
#define US_ECHO_MAX_US 25000                // about 4.3 m
#define US_MIN_RANGE_M 0.02
#define US_MAX_RANGE_M 4.0
#define US_FIELD_OF_VIEW 0.26               // rad
#define US_PUBLISH_HZ 10.0

// ---------------------------------------------------------------- LD19 lidar
#define LIDAR_PORT "/dev/ld19"              // udev name, see service/install_udev.sh
#define LIDAR_BAUD 230400
#define LIDAR_TOPIC "scan"
#define LIDAR_SCAN_CCW true

// ---------------------------------------------------------------- frames
// Sensor positions relative to base_link, metres and radians. MEASURE THESE ON THE ROBOT.
#define ODOM_FRAME "odom"
#define BASE_FRAME "base_link"
#define IMU_FRAME "imu_link"
#define IMU_X 0.000
#define IMU_Y 0.000
#define IMU_Z 0.050
#define IMU_ROLL 0.0
#define IMU_PITCH 0.0
#define IMU_YAW 0.0
#define LIDAR_FRAME "base_laser"
#define LIDAR_X 0.000
#define LIDAR_Y 0.000
#define LIDAR_Z 0.180
#define LIDAR_ROLL 0.0
#define LIDAR_PITCH 0.0
#define LIDAR_YAW 0.0
#define US_FRAME "ultrasonic_link"
#define US_X 0.130
#define US_Y 0.000
#define US_Z 0.060
#define US_ROLL 0.0
#define US_PITCH 0.0
#define US_YAW 0.0

// ---------------------------------------------------------------- bench tests (q_ros_base/tests)
// Used only by test_motors, test_sensors and test_acc. The robot sketch ignores them.
#define TEST_PWM_DUTY 0.50                  // fraction of PWM_MAX the motor tests drive at (MAX_DUTY caps it)
#define TEST_COUNTDOWN_S 10                 // pause before anything moves; any key typed in the monitor aborts
#define TEST_RUN_MS 4000                    // test_motors: time per direction per motor
#define TEST_RAMP_MS 500                    // test_motors: ramp up, limits start-up current
#define TEST_ACC_RAMP_MS 100                // test_acc: short, so the measured acceleration is the robot's, not the ramp's
#define TEST_ACC_RUNS 12                    // test_acc: alternating linear / rotation
#define TEST_ACC_RECORD_MS 1000             // test_acc: recording time per run
#define TEST_ACC_TICK_MS 20                 // test_acc: sample period
#define TEST_ACC_COAST_MS 1500              // test_acc: longest wait for the robot to stop after power is cut
#define TEST_SENSOR_PRINT_MS 1000           // test_sensors: refresh period
#define TEST_IMU_G_TOLERANCE 1.5            // m/s^2 from 9.81 at rest
#define TEST_IMU_GYRO_TOLERANCE 0.15        // rad/s from 0 at rest

