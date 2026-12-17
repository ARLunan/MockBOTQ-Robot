"""Layout of /mcu/telemetry. Keep in step with fillTelemetry() in sketch.ino."""
from dataclasses import dataclass

TOPIC = '/mcu/telemetry'
LENGTH = 16

FLAG_IMU_OK = 1 << 0
FLAG_RANGE_OK = 1 << 1
FLAG_OBSTACLE = 1 << 2
FLAG_CMD_TIMEOUT = 1 << 3
FLAG_LOW_BATTERY = 1 << 4
FLAG_MOTOR_FAULT = 1 << 5
FLAG_BATT_VALID = 1 << 6
FLAG_CURRENT_OK = 1 << 7
FLAG_OVERCURRENT = 1 << 11


@dataclass(frozen=True)
class Telemetry:
    seq: int
    millis: int
    ticks: tuple      # FL, FR, RL, RR
    accel: tuple      # m/s^2, IMU axes
    gyro: tuple       # rad/s, IMU axes
    range_m: float
    battery_v: float
    flags: int
    current_a: float

    def has(self, flag):
        return bool(self.flags & flag)

    @property
    def milestone(self):
        return (self.flags >> 8) & 0x7


def decode(data):
    """Return a Telemetry, or None if the array has the wrong length."""
    if len(data) != LENGTH:
        return None
    return Telemetry(
        seq=int(data[0]), millis=int(data[1]),
        ticks=tuple(int(v) for v in data[2:6]),
        accel=tuple(data[6:9]), gyro=tuple(data[9:12]),
        range_m=float(data[12]), battery_v=float(data[13]), flags=int(data[14]),
        current_a=float(data[15]))
