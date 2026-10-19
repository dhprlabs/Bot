#!/usr/bin/env python3
"""
Live Odom & Yaw Monitor.
Subscribes to odometry and displays real-time position (X, Y) and heading (Yaw in degrees).

Usage:
    python3 echo_yaw.py             # monitors /odom_wheel
    python3 echo_yaw.py /odom       # monitors /odom (EKF fused)
"""

import sys
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class OdomMonitor(Node):
    def __init__(self, topic: str):
        super().__init__('odom_yaw_monitor')
        self.topic = topic
        self.sub = self.create_subscription(Odometry, topic, self.odom_callback, 10)
        self.get_logger().info(f"Listening to [{self.topic}]... Press Ctrl+C to stop.\n")
        self.first_msg = True
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0

    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z_q = msg.pose.pose.orientation.z
        w_q = msg.pose.pose.orientation.w

        # Compute 2D Yaw angle (-180° to +180°)
        yaw_rad = 2.0 * math.atan2(z_q, w_q)
        yaw_deg = math.degrees(yaw_rad)

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        wz = msg.twist.twist.angular.z

        if self.first_msg:
            self.start_x = x
            self.start_y = y
            self.start_yaw = yaw_deg
            self.first_msg = False

        dx = x - self.start_x
        dy = y - self.start_y
        dist = math.hypot(dx, dy)

        # Print on a single continuously updating line in terminal
        output = (
            f"\r[ODOM] X: {x:+.3f}m | Y: {y:+.3f}m | "
            f"Yaw: {yaw_deg:+6.1f}° | "
            f"Rel dist: {dist:.3f}m | "
            f"Speed: ({vx:+.2f}, {vy:+.2f} m/s, {wz:+.2f} rad/s)"
        )
        sys.stdout.write(output)
        sys.stdout.flush()


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/odom_wheel'
    rclpy.init()
    node = OdomMonitor(topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nMonitor stopped.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
