"""Differential (skid-steer) kinematics and odometry. No ROS imports, so it is unit-testable."""
import math


def twist_to_wheels(v, w, radius, separation, max_wheel_speed):
    """Body velocity (m/s, rad/s) -> (left, right) wheel speeds in rad/s.

    If either side would exceed max_wheel_speed both are scaled, which keeps the turn radius.
    """
    left = (v - w * separation / 2.0) / radius
    right = (v + w * separation / 2.0) / radius
    peak = max(abs(left), abs(right))
    if peak > max_wheel_speed > 0:
        left *= max_wheel_speed / peak
        right *= max_wheel_speed / peak
    return left, right


class Odometry:
    def __init__(self, radius, separation, counts_per_rev):
        # counts_per_rev: one number, or one per wheel (FL, FR, RL, RR)
        if isinstance(counts_per_rev, (int, float)):
            counts_per_rev = (counts_per_rev,) * 4
        self.m_per_count = [2.0 * math.pi * radius / c for c in counts_per_rev]
        self.separation = separation
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self._ticks = None
        self._millis = None

    def reset_reference(self):
        """Forget the last sample (the MCU rebooted); the pose is kept."""
        self._ticks = None
        self.v = self.w = 0.0

    def update(self, ticks, millis):
        """ticks = (FL, FR, RL, RR) cumulative counts, millis = MCU clock."""
        if self._ticks is None or millis <= self._millis:
            self._ticks, self._millis = ticks, millis
            return
        dt = (millis - self._millis) / 1000.0
        d = [(n - o) * k for n, o, k in zip(ticks, self._ticks, self.m_per_count)]
        self._ticks, self._millis = ticks, millis

        left = (d[0] + d[2]) / 2.0
        right = (d[1] + d[3]) / 2.0
        ds = (left + right) / 2.0
        dyaw = (right - left) / self.separation
        mid = self.yaw + dyaw / 2.0
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        self.v, self.w = ds / dt, dyaw / dt
