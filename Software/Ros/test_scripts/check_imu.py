#!/usr/bin/env python3
"""
IMU Orientation & Alignment Diagnostic Tool.
Monitors /imu/data and displays Roll, Pitch, Yaw (degrees) and accelerations.
Helps verify sensor mounting alignment with robot base_link.

Usage:
    python3 check_imu.py
    python3 check_imu.py /imu/data
"""
"""
ros2 run bno08x_driver bno08x_driver --ros-args -p i2c.bus:=/dev/i2c-7 -p i2c.address:=0x4A -p frame_id:=imu_link -r /imu:=/imu/data

"""


import sys
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


def quaternion_to_euler(x, y, z, w):
    """Convert quaternion to roll, pitch, yaw in degrees (standard ROS order)."""
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    # Pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(90.0, sinp)
    else:
        pitch = math.degrees(math.asin(sinp))

    # Yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))

    return roll, pitch, yaw


def quat_mult(q1, q2):
    """Multiply two quaternions (x, y, z, w)."""
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2
    )


class ImuMonitor(Node):
    def __init__(self, topic: str = '/imu/data'):
        super().__init__('imu_monitor_tool')
        self.topic = topic
        self.sub = self.create_subscription(Imu, topic, self.imu_callback, 10)
        self.first_yaw = None

        # Rotation from imu_link to base_link: +90° around Z to map Y_imu -> X_base
        s = math.sin(math.radians(45.0))
        c = math.cos(math.radians(45.0))
        self.q_imu_to_base = (0.0, 0.0, s, c)

        print(f"\n=======================================================")
        print(f"             BNO085 IMU ALIGNMENT MONITOR             ")
        print(f"=======================================================")
        print(f"Listening on: [{self.topic}]")
        print("Sensor Mounting: Y-axis is Forward")
        print("  - Robot Frame: Roll = tilt left/right, Pitch = nose up/down")
        print("  - Turn Left (CCW) -> Yaw INCREASES (+)")
        print("=======================================================\n")

    def imu_callback(self, msg: Imu):
        q = msg.orientation
        a = msg.linear_acceleration

        # Raw sensor frame
        s_roll, s_pitch, s_yaw = quaternion_to_euler(q.x, q.y, q.z, q.w)

        # Transformed into Robot base_link frame (unswaps roll/pitch)
        q_base = quat_mult((q.x, q.y, q.z, q.w), self.q_imu_to_base)
        r_roll, r_pitch, r_yaw = quaternion_to_euler(q_base[0], q_base[1], q_base[2], q_base[3])

        if self.first_yaw is None:
            self.first_yaw = r_yaw

        rel_yaw = r_yaw - self.first_yaw
        if rel_yaw > 180.0:
            rel_yaw -= 360.0
        elif rel_yaw < -180.0:
            rel_yaw += 360.0

        # Robot acceleration: Y_imu -> X_robot (forward), X_imu -> -Y_robot
        ax_robot = a.y
        ay_robot = -a.x
        az_robot = a.z

        output = (
            f"\r[ROBOT FRAME] Roll:{r_roll:+5.1f}° | Pitch:{r_pitch:+5.1f}° | Yaw:{r_yaw:+6.1f}° | "
            f"Rel:{rel_yaw:+6.1f}° | "
            f"Accel (Fwd:{ax_robot:+4.1f}, Left:{ay_robot:+4.1f}, Up:{az_robot:+4.1f}) m/s²"
        )
        sys.stdout.write(output)
        sys.stdout.flush()


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/imu/data'
    rclpy.init()
    node = ImuMonitor(topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n\n[INFO] IMU monitor stopped.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    main()
