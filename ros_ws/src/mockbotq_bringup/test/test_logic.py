"""Unit tests for the parts that don't need ROS:  python3 -m pytest test/"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from mockbotq_bringup import telemetry as tm                  # noqa: E402
from mockbotq_bringup.kinematics import Odometry, twist_to_wheels  # noqa: E402

R, L, CPR = 0.04, 0.216, 1100


def test_straight():
    assert twist_to_wheels(0.4, 0, R, L, 20) == pytest.approx((10, 10))


def test_turn_left_in_place():
    left, right = twist_to_wheels(0, 1.0, R, L, 20)
    assert left == pytest.approx(-2.7) and right == pytest.approx(2.7)


def test_saturation_keeps_ratio():
    a = twist_to_wheels(0.5, 2.0, R, L, 100)
    b = twist_to_wheels(0.5, 2.0, R, L, 10)
    assert max(map(abs, b)) == pytest.approx(10)
    assert b[0] / b[1] == pytest.approx(a[0] / a[1])


def test_one_revolution():
    o = Odometry(R, L, CPR)
    o.update((0, 0, 0, 0), 0)
    o.update((CPR,) * 4, 1000)
    assert o.x == pytest.approx(math.pi * 0.08)
    assert o.y == pytest.approx(0) and o.yaw == pytest.approx(0)
    assert o.v == pytest.approx(math.pi * 0.08)


def test_rotation_sign():
    o = Odometry(R, L, CPR)
    o.update((0, 0, 0, 0), 0)
    o.update((-100, 100, -100, 100), 100)
    assert o.yaw > 0 and o.x == pytest.approx(0)


def test_mcu_reboot_keeps_pose():
    o = Odometry(R, L, CPR)
    o.update((0, 0, 0, 0), 0)
    o.update((CPR,) * 4, 1000)
    o.reset_reference()
    o.update((0, 0, 0, 0), 50)
    assert o.x == pytest.approx(math.pi * 0.08)


def test_decode():
    t = tm.decode([7, 1234, 1, 2, 3, 4, 0, 0, 9.8, 0, 0, 0.1, 0.5, 11.9, 0xBC3, 6.4])
    assert t.ticks == (1, 2, 3, 4) and t.milestone == 3
    assert t.has(tm.FLAG_IMU_OK) and t.has(tm.FLAG_RANGE_OK)
    assert t.current_a == 6.4
    assert t.has(tm.FLAG_OVERCURRENT) and t.has(tm.FLAG_CURRENT_OK)
    assert tm.decode([1, 2, 3]) is None


def test_counts_per_wheel():
    o = Odometry(R, L, (1100, 550, 1100, 550))
    o.update((0, 0, 0, 0), 0)
    o.update((1100, 550, 1100, 550), 1000)
    assert o.x == pytest.approx(math.pi * 0.08) and o.yaw == pytest.approx(0)


def test_config_header():
    from mockbotq_bringup.config import cfg, max_wheel_speed
    assert cfg['HC05_Trig'] == 2 and cfg['HC05_Echo'] == 10
    assert cfg['INA_ADDR'] == 0x40 and cfg['LIDAR_PORT'] == '/dev/ld19'
    assert cfg['MOTOR1_INV'] is True and cfg['WHEEL_DIAMETER'] == pytest.approx(0.08)
    assert 'PWM_MAX' not in cfg
    assert max_wheel_speed(cfg) == pytest.approx(17.09, abs=0.01)
