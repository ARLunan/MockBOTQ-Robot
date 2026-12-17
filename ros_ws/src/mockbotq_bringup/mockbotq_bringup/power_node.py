"""/mcu/telemetry -> /current (A), /voltage (V), /battery_state, and the overcurrent stop.

Overcurrent and wheel stall are detected and latched on the MCU, which cuts the motors without
waiting for Linux. While the MCU reports either latch, this node publishes a zero Twist on /safety_vel,
twist_mux's highest-priority input, so /cmd_vel is held at zero for the whole system.
Clear it with:  ros2 service call /reset_overcurrent std_srvs/srv/Trigger
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32, Float64MultiArray

from . import telemetry as tm
from .config import cfg


class PowerNode(Node):
    def __init__(self):
        super().__init__('power_node')
        self.tripped = False
        self.current_pub = self.create_publisher(Float32, '/current', 10)
        self.voltage_pub = self.create_publisher(Float32, '/voltage', 10)
        self.batt_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.stop_pub = self.create_publisher(Twist, '/safety_vel', 10)
        self.create_subscription(Float64MultiArray, tm.TOPIC, self.on_telemetry, 10)

    def on_telemetry(self, msg):
        t = tm.decode(msg.data)
        if t is None:
            return
        log = self.get_logger()
        if t.has(tm.FLAG_OVERCURRENT) or t.has(tm.FLAG_MOTOR_FAULT):
            self.stop_pub.publish(Twist())   # held for a stalled wheel as well as overcurrent
        if t.has(tm.FLAG_OVERCURRENT):
            if not self.tripped:
                log.error(f'OVERCURRENT (now {t.current_a:.2f} A): motors off, /cmd_vel held at '
                          'zero. Clear the stall, then call /reset_overcurrent')
        elif self.tripped:
            log.info('overcurrent cleared')
        self.tripped = t.has(tm.FLAG_OVERCURRENT)

        if t.has(tm.FLAG_CURRENT_OK):
            self.current_pub.publish(Float32(data=t.current_a))
        elif t.milestone >= 3:
            log.warning(f"no reading from the INA237 (check wiring, address {cfg['INA_ADDR']:#x})",
                        throttle_duration_sec=10.0)
        if t.has(tm.FLAG_BATT_VALID):
            self.voltage_pub.publish(Float32(data=t.battery_v))
            if t.seq % 10 == 0:
                b = BatteryState()
                b.header.stamp = self.get_clock().now().to_msg()
                b.voltage = t.battery_v
                b.current = -t.current_a if t.has(tm.FLAG_CURRENT_OK) else math.nan  # <0: discharging
                b.charge = b.capacity = b.design_capacity = b.percentage = math.nan
                b.temperature = math.nan
                b.present = True
                self.batt_pub.publish(b)


def main(args=None):
    rclpy.init(args=args)
    node = PowerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
