"""/cmd_vel -> wheel speeds for the MCU, and encoder ticks -> /odom/unfiltered + /joint_states.

Safety: a /cmd_vel older than cmd_timeout is replaced by a disabled zero command. /mcu/cmd keeps
flowing at cmd_rate regardless, because the MCU also uses it as its link heartbeat.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry as OdometryMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
from std_srvs.srv import Trigger

from . import telemetry as tm
from .config import cfg, max_wheel_speed
from .kinematics import Odometry, twist_to_wheels


def clamp(value, limit):
    return max(-limit, min(limit, value))


def mcu_cmd(left, right, enable):
    """/mcu/cmd message. layout.dim must not be empty: the MsgPack library on the MCU
    (0.4.2) treats an empty array as a decode error and the whole command is rejected."""
    msg = Float64MultiArray(data=[float(left), float(right), float(enable)])
    msg.layout.dim = [MultiArrayDimension(label='cmd', size=3, stride=3)]
    return msg


class BaseController(Node):
    def __init__(self):
        super().__init__('base_controller')
        self.radius = cfg['WHEEL_DIAMETER'] / 2.0
        self.separation = cfg['LR_WHEELS_DISTANCE'] * cfg['WHEEL_SEPARATION_MULTIPLIER']
        self.cpr = tuple(float(cfg[f'COUNTS_PER_REV{i}']) for i in range(1, 5))
        scale = min(1.0, max(0.0, cfg['MAX_VEL_SCALE']))
        self.max_v = cfg['MAX_LINEAR_VEL'] * scale
        self.max_w = cfg['MAX_ANGULAR_VEL'] * scale
        self.max_wheel = max_wheel_speed(cfg)
        self.cmd_timeout = cfg['CMD_TIMEOUT_MS'] / 1000.0
        cmd_rate = cfg['CMD_RATE_HZ']
        self.odom_frame = cfg['ODOM_FRAME']
        self.base_frame = cfg['BASE_FRAME']
        self.joints = ['front_left_wheel_joint', 'front_right_wheel_joint',
                       'rear_left_wheel_joint', 'rear_right_wheel_joint']

        self.odom = Odometry(self.radius, self.separation, self.cpr)
        self.v = self.w = 0.0
        self.last_cmd = None
        self.last_seq = None
        self.last_flags = None
        self.prev = None
        self.reset_frames = 0

        self.create_service(Trigger, '/reset_overcurrent', self.on_reset)
        self.cmd_pub = self.create_publisher(Float64MultiArray, '/mcu/cmd', 1)
        self.odom_pub = self.create_publisher(OdometryMsg, '/odom/unfiltered', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(Float64MultiArray, tm.TOPIC, self.on_telemetry, 10)
        self.create_timer(1.0 / cmd_rate, self.send)

    def on_reset(self, request, response):
        self.reset_frames = 5
        self.last_cmd = None          # whatever was being driven before is void
        response.success = True
        response.message = f"reset sent to the MCU; it is refused while current is above {cfg['OVERCURRENT_CLEAR_A']} A"
        return response

    def on_cmd_vel(self, msg):
        v, w = msg.linear.x, msg.angular.z
        if not (math.isfinite(v) and math.isfinite(w)):
            return
        self.v = clamp(v, self.max_v)
        self.w = clamp(w, self.max_w)
        self.last_cmd = time.monotonic()

    def send(self):
        if self.reset_frames > 0:
            self.reset_frames -= 1
            self.cmd_pub.publish(mcu_cmd(0.0, 0.0, 2.0))
            return
        fresh = self.last_cmd is not None and time.monotonic() - self.last_cmd < self.cmd_timeout
        left = right = 0.0
        if fresh:
            left, right = twist_to_wheels(self.v, self.w, self.radius, self.separation,
                                          self.max_wheel)
        self.cmd_pub.publish(mcu_cmd(left, right, 1.0 if fresh else 0.0))

    def on_telemetry(self, msg):
        t = tm.decode(msg.data)
        if t is None:
            self.get_logger().error(f'telemetry has {len(msg.data)} values, expected {tm.LENGTH}: '
                                    'sketch and ROS package are different versions',
                                    throttle_duration_sec=5.0)
            return
        if self.last_seq is None or t.seq <= self.last_seq:
            self.get_logger().info(f'MCU telemetry started (milestone {t.milestone})')
            self.odom.reset_reference()
            self.prev = None
        self.last_seq = t.seq
        self.report(t)
        self.odom.update(t.ticks, t.millis)
        stamp = self.get_clock().now().to_msg()

        o = OdometryMsg()
        o.header.stamp = stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = self.odom.x
        o.pose.pose.position.y = self.odom.y
        o.pose.pose.orientation.z = math.sin(self.odom.yaw / 2.0)
        o.pose.pose.orientation.w = math.cos(self.odom.yaw / 2.0)
        o.twist.twist.linear.x = self.odom.v
        o.twist.twist.angular.z = self.odom.w
        for i, var in enumerate([0.01, 0.01, 1e6, 1e6, 1e6, 0.05]):
            o.pose.covariance[i * 7] = var
        for i, var in enumerate([0.002, 0.001, 1e6, 1e6, 1e6, 0.05]):
            o.twist.covariance[i * 7] = var
        self.odom_pub.publish(o)

        rad_per_count = [2.0 * math.pi / c for c in self.cpr]
        j = JointState()
        j.header.stamp = stamp
        j.name = list(self.joints)
        j.position = [n * k for n, k in zip(t.ticks, rad_per_count)]
        if self.prev is not None and t.millis > self.prev.millis:
            dt = (t.millis - self.prev.millis) / 1000.0
            j.velocity = [(n - o_) * k / dt for n, o_, k in zip(t.ticks, self.prev.ticks, rad_per_count)]
        self.prev = t
        self.joint_pub.publish(j)

    def report(self, t):
        watched = t.flags & (tm.FLAG_OBSTACLE | tm.FLAG_LOW_BATTERY | tm.FLAG_MOTOR_FAULT)
        if watched == self.last_flags:
            return
        self.last_flags = watched
        log = self.get_logger()
        if t.has(tm.FLAG_MOTOR_FAULT):
            log.error('MCU: a wheel stalled, motors off and latched. Check the wheel and its '
                      'encoder, then call /reset_overcurrent')
        elif t.has(tm.FLAG_LOW_BATTERY):
            log.error('MCU: battery below minimum, motors off until the MCU is reset.')
        elif t.has(tm.FLAG_OBSTACLE):
            why = f"obstacle within {cfg['STOP_DISTANCE_M'] * 100:.0f} cm" if t.has(tm.FLAG_RANGE_OK) else 'ultrasonic not responding'
            log.warning(f'MCU: forward motion blocked ({why}). Reverse and turning still work.')
        else:
            log.info('MCU: no safety stops active')


def main(args=None):
    rclpy.init(args=args)
    node = BaseController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
