#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from adafruit_extended_bus import ExtendedI2C
from adafruit_bno08x import (BNO_REPORT_ACCELEROMETER,
                             BNO_REPORT_GAME_ROTATION_VECTOR,
                             BNO_REPORT_GYROSCOPE)
from adafruit_bno08x.i2c import BNO08X_I2C


class Bno085ImuNode(Node):
    def __init__(self):
        super().__init__('bno_imu_node')
        self.declare_parameter('i2c_address', 0x4A)
        self.declare_parameter('i2c_bus', 7)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate_hz', 50.0)

        addr = self.get_parameter('i2c_address').get_parameter_value().integer_value
        bus  = self.get_parameter('i2c_bus').get_parameter_value().integer_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        rate = self.get_parameter('rate_hz').get_parameter_value().double_value

        self.sensor = BNO08X_I2C(ExtendedI2C(bus), address=addr)
        self.sensor.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR)
        self.sensor.enable_feature(BNO_REPORT_GYROSCOPE)
        self.sensor.enable_feature(BNO_REPORT_ACCELEROMETER)

        self.pub = self.create_publisher(Imu, '/imu/data', 10)
        self.timer = self.create_timer(1.0 / rate, self.tick)

    def tick(self):
        try:
            qi, qj, qk, qr = self.sensor.game_quaternion   # (x, y, z, w)
            g = self.sensor.gyro
            a = self.sensor.acceleration
        except Exception as e:
            self.get_logger().warn(f"[IMU]: read failed: {e}", throttle_duration_sec=2.0)
            return

        norm = math.sqrt(qi * qi + qj * qj + qk * qk + qr * qr)
        if norm < 0.5:
            return

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation.x = qi / norm
        msg.orientation.y = qj / norm
        msg.orientation.z = qk / norm
        msg.orientation.w = qr / norm
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = g
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = a
        msg.orientation_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.02]
        msg.angular_velocity_covariance = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]
        msg.linear_acceleration_covariance = [0.05, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.05]
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(Bno085ImuNode())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()