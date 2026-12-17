"""/mcu/telemetry -> /ultrasonic/range (sensor_msgs/Range).

For display, logging and Nav2. The 20 cm stop itself happens on the MCU and does not depend on
this node. Following REP 117, "nothing in range" is +inf.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Float64MultiArray

from . import telemetry as tm
from .config import cfg


class UltrasonicNode(Node):
    def __init__(self):
        super().__init__('ultrasonic_node')
        self.frame = cfg['US_FRAME']
        self.min_range = cfg['US_MIN_RANGE_M']
        self.max_range = cfg['US_MAX_RANGE_M']
        self.fov = cfg['US_FIELD_OF_VIEW']
        period = 1.0 / cfg['US_PUBLISH_HZ']
        self.latest = None
        self.pub = self.create_publisher(Range, '/ultrasonic/range', qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, tm.TOPIC, self.on_telemetry, 10)
        self.create_timer(period, self.publish)

    def on_telemetry(self, msg):
        t = tm.decode(msg.data)
        if t is not None:
            self.latest = t

    def publish(self):
        t, self.latest = self.latest, None   # publish nothing if telemetry stopped
        if t is None or not t.has(tm.FLAG_RANGE_OK):
            return
        m = Range()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame
        m.radiation_type = Range.ULTRASOUND
        m.field_of_view = self.fov
        m.min_range, m.max_range = self.min_range, self.max_range
        if t.range_m > self.max_range:
            m.range = math.inf
        elif t.range_m < self.min_range:
            m.range = -math.inf
        else:
            m.range = t.range_m
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
