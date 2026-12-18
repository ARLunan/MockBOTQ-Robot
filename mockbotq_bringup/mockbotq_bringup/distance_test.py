"""Drive a set distance by odometry and report it, to compare against a tape measure.

    ros2 run mockbotq_bringup distance_test                 # 1.0 m at 0.15 m/s
    ros2 run mockbotq_bringup distance_test --ros-args -p distance:=2.0 -p speed:=0.2
    ros2 run mockbotq_bringup distance_test --ros-args -p distance:=-1.0   # backwards

Publishes on /nav_vel, the lowest-priority twist_mux input, so the joystick overrides it.
Ctrl-C stops the robot (commands stop, and both watchdogs expire within 300 ms).
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class DistanceTest(Node):
    def __init__(self):
        super().__init__('distance_test')
        p = self.declare_parameter
        self.target = p('distance', 1.0).value
        self.speed = abs(p('speed', 0.15).value)
        self.timeout = p('timeout', abs(self.target) / max(self.speed, 0.01) * 2 + 5).value
        self.start = self.pos = None
        self.t0 = self.now()
        self.done_at = None
        self.result = None
        self.pub = self.create_publisher(Twist, '/nav_vel', 10)
        self.create_subscription(Odometry, '/odom/unfiltered', self.on_odom, 10)
        self.create_timer(0.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def travelled(self):
        return math.dist(self.pos, self.start) if self.start and self.pos else 0.0

    def tick(self):
        t = self.now()
        if self.done_at is not None:
            self.pub.publish(Twist())
            if t - self.done_at > 1.0:     # let it settle, then report
                d = self.travelled()
                self.get_logger().info(
                    f'odometry says {d:.3f} m (asked for {abs(self.target):.3f} m). '
                    'Now measure the real distance with a tape.')
                self.result = 0
            return
        if self.start is None:
            if self.pos is not None:
                self.start, self.t0 = self.pos, t
                self.get_logger().info(f'driving {self.target:+.2f} m at {self.speed:.2f} m/s')
            elif t - self.t0 > 5.0:
                self.get_logger().error('no /odom/unfiltered after 5 s; is base.launch.py running?')
                self.result = 1
            return
        if self.travelled() >= abs(self.target):
            self.done_at = t
        elif t - self.t0 > self.timeout:
            self.get_logger().error(
                f'gave up after {self.timeout:.0f} s at {self.travelled():.3f} m '
                '(obstacle stop, motor fault, joystick override, or milestone 2/3?)')
            self.pub.publish(Twist())
            self.result = 1
        else:
            cmd = Twist()
            cmd.linear.x = math.copysign(self.speed, self.target)
            self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = DistanceTest()
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        code = node.result or 0
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
