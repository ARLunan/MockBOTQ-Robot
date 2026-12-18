"""Read q_ros_base/sketch/mockbotq_config.h, the single source of fixed parameters.

    from .config import cfg
    cfg['WHEEL_DIAMETER']   ->  0.08

Only simple `#define NAME value` lines are read (numbers, true/false, "strings"); defines that are
C expressions, such as PWM_MAX, are for the sketch and are skipped.
"""
import math
import os
import re

FILENAME = 'mockbotq_config.h'
_DEFINE = re.compile(r'^\s*#define\s+(\w+)[ \t]+("[^"]*"|[^\s/]+)[ \t]*(?://.*)?$')


def _value(text):
    if text.startswith('"'):
        return text[1:-1]
    if text in ('true', 'false'):
        return text == 'true'
    for kind in (lambda t: int(t, 0), float):
        try:
            return kind(text)
        except ValueError:
            pass
    return None


def parse(path):
    out = {}
    with open(path) as f:
        for line in f:
            m = _DEFINE.match(line)
            if m:
                value = _value(m.group(2))
                if value is not None:
                    out[m.group(1)] = value
    return out


def find():
    here = os.path.dirname(os.path.realpath(__file__))
    candidates = [os.environ.get('MOCKBOTQ_CONFIG')]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(get_package_share_directory('mockbotq_bringup'),
                                       'config', FILENAME))
    except Exception:      # not built / no ROS environment (unit tests)
        pass
    # source tree: <repo>/mockbotq_bringup/mockbotq_bringup/config.py -> <repo>/q_ros_base/sketch
    candidates.append(os.path.join(here, '..', '..', 'q_ros_base', 'sketch', FILENAME))
    for path in candidates:
        if path and os.path.isfile(path):
            return os.path.realpath(path)
    raise FileNotFoundError(f'{FILENAME} not found. Build mockbotq_bringup with colcon, or set MOCKBOTQ_CONFIG '
                            'to its full path.')


def max_wheel_speed(c):
    """rad/s. Same formula as Kinematics in kinematics.h."""
    volts = min(c['MOTOR_POWER_MAX_VOLTAGE'], c['MOTOR_OPERATING_VOLTAGE'])
    rpm = volts / c['MOTOR_OPERATING_VOLTAGE'] * c['MOTOR_MAX_RPM'] * c['MAX_RPM_RATIO']
    return rpm * 2.0 * math.pi / 60.0


cfg = parse(find())
