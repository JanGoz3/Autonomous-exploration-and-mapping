#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class ImuBiasCalibrator(Node):
    def __init__(self):
        super().__init__('imu_bias_calibrator')
        self.declare_parameter('calib_samples', 100)
        self.target_samples = self.get_parameter('calib_samples').value

        self.samples = []
        self.bias = [0.0, 0.0, 0.0]
        self.calibrated = False

        self.sub = self.create_subscription(Imu, '/imu/data', self.cb, 50)
        self.pub = self.create_publisher(Imu, '/imu/data_calibrated', 50)
        self.get_logger().info(
            f'Collecting {self.target_samples} stationary IMU samples for gyro bias calibration...'
        )

    def cb(self, msg: Imu):
        if not self.calibrated:
            self.samples.append((
                msg.angular_velocity.x,
                msg.angular_velocity.y,
                msg.angular_velocity.z,
            ))
            if len(self.samples) >= self.target_samples:
                n = len(self.samples)
                self.bias = [sum(s[i] for s in self.samples) / n for i in range(3)]
                self.calibrated = True
                deg = [math.degrees(b) for b in self.bias]
                self.get_logger().info(
                    f'Calibrated gyro bias (deg/s): x={deg[0]:.2f}, y={deg[1]:.2f}, z={deg[2]:.2f}'
                )
            return

        msg.angular_velocity.x -= self.bias[0]
        msg.angular_velocity.y -= self.bias[1]
        msg.angular_velocity.z -= self.bias[2]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImuBiasCalibrator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
