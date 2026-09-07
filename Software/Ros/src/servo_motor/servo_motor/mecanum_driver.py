#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray

from .st3215 import ST3215


class MecanumDriverNode(Node):
    def __init__(self):
        super().__init__('mecanum_driver_node')

        # Motor IDs — one per wheel
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('fl_motor_id', 4)  # front-left
        self.declare_parameter('fr_motor_id', 2)  # front-right
        self.declare_parameter('rl_motor_id', 3)  # rear-left
        self.declare_parameter('rr_motor_id', 1)  # rear-right

        # Robot geometry (meters) — used for the rotation term
        self.declare_parameter('wheel_radius', 0.04)      # radius of mecanum wheel
        self.declare_parameter('wheel_base_x', 0.0665)       # half distance between front/rear axles
        self.declare_parameter('wheel_base_y', 0.075)       # half distance between left/right wheels

        self.declare_parameter('max_speed_scale', 1500)

        port = self.get_parameter('port').get_parameter_value().string_value
        self.fl_id = self.get_parameter('fl_motor_id').get_parameter_value().integer_value
        self.fr_id = self.get_parameter('fr_motor_id').get_parameter_value().integer_value
        self.rl_id = self.get_parameter('rl_motor_id').get_parameter_value().integer_value
        self.rr_id = self.get_parameter('rr_motor_id').get_parameter_value().integer_value

        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.lx = self.get_parameter('wheel_base_x').get_parameter_value().double_value
        self.ly = self.get_parameter('wheel_base_y').get_parameter_value().double_value
        self.speed_scale = self.get_parameter('max_speed_scale').get_parameter_value().integer_value

        self.motor_ids = [self.fl_id, self.fr_id, self.rl_id, self.rr_id]

        self.get_logger().info(f"[INIT]: mecanum servo driver on port: {port}")

        try:
            self.servo = ST3215(port)
        except Exception as e:
            self.get_logger().error(f"[FAILED]: to open port {port}: {str(e)}")
            raise e

        # Continuous speed mode + enable torque on all four servos
        for mid in self.motor_ids:
            self.servo.SetMode(mid, 1)
            self.servo.StartServo(mid)

        # Subscribers & Publishers
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.telemetry_pub = self.create_publisher(Float32MultiArray, '/telemetry', 10)

        # Watchdog: stop motors if no /cmd_vel received recently
        self.last_cmd_time = self.get_clock().now()
        self.cmd_timeout_sec = 0.5
        self.watchdog_timer = self.create_timer(0.1, self.watchdog_check)

        self.telemetry_timer = self.create_timer(1.0, self.publish_telemetry)
        self.get_logger().info("[LISTENING]: /cmd_vel")

    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd_time = self.get_clock().now()

        vx = msg.linear.x
        vy = msg.linear.y
        wz = msg.angular.z

        # Standard mecanum inverse kinematics (wheel linear speed, m/s)
        k = self.lx + self.ly
        fl = vx - vy - k * wz
        fr = vx + vy + k * wz
        rl = vx + vy - k * wz
        rr = vx - vy + k * wz

        # Convert wheel linear speed -> servo speed units, scaled by wheel radius
        fl_speed = int((fl / self.wheel_radius) * self.speed_scale)
        fr_speed = int((fr / self.wheel_radius) * self.speed_scale)
        rl_speed = int((rl / self.wheel_radius) * self.speed_scale)
        rr_speed = int((rr / self.wheel_radius) * self.speed_scale)

        # Right-side motors are mechanically mirrored relative to left-side —
        # invert sign so positive command still drives the robot forward
        self.servo.Rotate(self.fl_id, fl_speed)
        self.servo.Rotate(self.fr_id, -fr_speed)
        self.servo.Rotate(self.rl_id, rl_speed)
        self.servo.Rotate(self.rr_id, -rr_speed)

    def watchdog_check(self):
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if elapsed > self.cmd_timeout_sec:
            for mid in self.motor_ids:
                self.servo.Rotate(mid, 0)

    def publish_telemetry(self):
        data = []
        for mid in self.motor_ids:
            v = self.servo.ReadVoltage(mid)
            c = self.servo.ReadCurrent(mid)
            t = self.servo.ReadTemperature(mid)
            data.extend([
                v if v is not None else 0.0,
                c if c is not None else 0.0,
                float(t) if t is not None else 0.0,
            ])

        msg = Float32MultiArray()
        msg.data = data
        self.telemetry_pub.publish(msg)

    def destroy_node(self):
        for mid in self.motor_ids:
            self.servo.Rotate(mid, 0)
            self.servo.StopServo(mid)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = MecanumDriverNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()