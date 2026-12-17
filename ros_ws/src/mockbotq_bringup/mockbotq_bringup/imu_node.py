"""/mcu/telemetry -> /imu/data_raw (as measured) and /imu/data (gyro bias removed).

The bias is averaged over the first `calibration_samples` readings in which the gyro is steady,
so keep the robot still for about 3 s after start. /imu/data is not published until that is done.
No orientation is estimated (orientation_covariance[0] = -1); the EKF uses the yaw rate only.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray

from . import telemetry as tm
from .config import cfg


class BiasEstimator:
    def __init__(self, samples, max_spread):
        self.samples, self.max_spread = samples, max_spread
        self.buf = []
        self.bias = None

    def add(self, gyro):
        if self.bias is not None:
            return
        self.buf.append(gyro)
        for axis in range(3):
            vals = [g[axis] for g in self.buf]
            if max(vals) - min(vals) > self.max_spread:
                self.buf = []   # it moved: start over
                return
        if len(self.buf) >= self.samples:
            self.bias = tuple(sum(g[a] for g in self.buf) / len(self.buf) for a in range(3))


class ImuNode(Node):
    def __init__(self):
        super().__init__('imu_node')
        self.frame = cfg['IMU_FRAME']
        self.bias = BiasEstimator(cfg['IMU_CALIBRATION_SAMPLES'], cfg['IMU_CALIBRATION_MAX_SPREAD'])
        self.announced = False
        self.raw_pub = self.create_publisher(Imu, '/imu/data_raw', qos_profile_sensor_data)
        self.pub = self.create_publisher(Imu, '/imu/data', 10)
        self.create_subscription(Float64MultiArray, tm.TOPIC, self.on_telemetry, 10)

    def make(self, stamp, accel, gyro):
        m = Imu()
        m.header.stamp = stamp
        m.header.frame_id = self.frame
        m.orientation_covariance[0] = -1.0
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = accel
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyro
        for i in (0, 4, 8):
            m.angular_velocity_covariance[i] = 0.0004
            m.linear_acceleration_covariance[i] = 0.04
        return m

    def on_telemetry(self, msg):
        t = tm.decode(msg.data)
        if t is None:
            return
        if not t.has(tm.FLAG_IMU_OK):
            self.get_logger().warning(f"MCU reports no IMU (check wiring, address {cfg['IMU_ADDR']:#x})",
                                      throttle_duration_sec=10.0)
            return
        stamp = self.get_clock().now().to_msg()
        self.raw_pub.publish(self.make(stamp, t.accel, t.gyro))
        self.bias.add(t.gyro)
        b = self.bias.bias
        if b is None:
            self.get_logger().info('calibrating gyro bias, keep the robot still',
                                   throttle_duration_sec=5.0)
            return
        if not self.announced:
            self.announced = True
            self.get_logger().info('gyro bias %.4f %.4f %.4f rad/s; publishing /imu/data' % b)
        self.pub.publish(self.make(stamp, t.accel, tuple(g - o for g, o in zip(t.gyro, b))))


def main(args=None):
    rclpy.init(args=args)
    node = ImuNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
