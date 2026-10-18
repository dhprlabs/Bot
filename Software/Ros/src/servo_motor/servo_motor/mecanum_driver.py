#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray

from .st3215 import ST3215

import math
from nav_msgs.msg import Odometry
from .group_sync_write import GroupSyncWrite
from .values import STS_GOAL_SPEED_L, MAX_SPEED, COMM_SUCCESS

STEPS_PER_REV = 4096.0


class MecanumDriverNode(Node):
    def __init__(self):
        super().__init__('mecanum_driver_node')

        # Motor IDs — one per wheel
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('fl_motor_id', 4)  # front-left
        self.declare_parameter('fr_motor_id', 2)  # front-right
        self.declare_parameter('rl_motor_id', 3)  # rear-left
        self.declare_parameter('rr_motor_id', 1)  # rear-right

        # Per-wheel direction (+1 or -1). Flip a value if that wheel spins the wrong way.
        self.declare_parameter('fl_dir', -1)
        self.declare_parameter('fr_dir', 1)
        self.declare_parameter('rl_dir', -1)
        self.declare_parameter('rr_dir', 1)

        # Robot geometry (meters) — used for the rotation term
        self.declare_parameter('wheel_radius', 0.04)      # radius of mecanum wheel
        self.declare_parameter('wheel_base_x', 0.0665)    # half distance between front/rear axles
        self.declare_parameter('wheel_base_y', 0.075)     # half distance between left/right wheels

        self.declare_parameter('max_speed_scale', STEPS_PER_REV / (2.0 * math.pi))

        # Limits / timing
        self.declare_parameter('max_servo_speed', 3000)   # clamp, ST3215 tops out around here
        self.declare_parameter('control_rate_hz', 30.0)   # how often servos are updated
        self.declare_parameter('cmd_timeout_sec', 0.6)    # stop if no /cmd_vel for this long
        self.declare_parameter('telemetry_period_sec', 2.0)
        
        self.declare_parameter('use_sync_write', True)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        port = self.get_parameter('port').get_parameter_value().string_value
        self.fl_id = self.get_parameter('fl_motor_id').get_parameter_value().integer_value
        self.fr_id = self.get_parameter('fr_motor_id').get_parameter_value().integer_value
        self.rl_id = self.get_parameter('rl_motor_id').get_parameter_value().integer_value
        self.rr_id = self.get_parameter('rr_motor_id').get_parameter_value().integer_value

        self.fl_dir = self.get_parameter('fl_dir').get_parameter_value().integer_value
        self.fr_dir = self.get_parameter('fr_dir').get_parameter_value().integer_value
        self.rl_dir = self.get_parameter('rl_dir').get_parameter_value().integer_value
        self.rr_dir = self.get_parameter('rr_dir').get_parameter_value().integer_value

        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.lx = self.get_parameter('wheel_base_x').get_parameter_value().double_value
        self.ly = self.get_parameter('wheel_base_y').get_parameter_value().double_value
        self.speed_scale = self.get_parameter('max_speed_scale').get_parameter_value().double_value
        self.use_sync_write = self.get_parameter('use_sync_write').get_parameter_value().bool_value
        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.max_servo_speed = self.get_parameter('max_servo_speed').get_parameter_value().integer_value
        control_rate = self.get_parameter('control_rate_hz').get_parameter_value().double_value
        self.cmd_timeout_sec = self.get_parameter('cmd_timeout_sec').get_parameter_value().double_value
        telemetry_period = self.get_parameter('telemetry_period_sec').get_parameter_value().double_value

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

        self.sync_speed = GroupSyncWrite(self.servo, STS_GOAL_SPEED_L, 2)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_odom_time = self.get_clock().now()

        # Latest command (the callback only stores it; the control loop writes to the bus)
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.last_speeds = None   # last speeds actually sent to the servos
        self.moving = False

        # Depth 1: never build up a backlog of old commands
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 1)
        self.telemetry_pub = self.create_publisher(Float32MultiArray, '/telemetry', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom_wheel', 10)

        self.control_timer = self.create_timer(1.0 / control_rate, self.control_loop)
        self.telemetry_timer = self.create_timer(telemetry_period, self.publish_telemetry)
        self.get_logger().info("[LISTENING]: /cmd_vel")

    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd_time = self.get_clock().now()
        self.vx = msg.linear.x
        self.vy = -msg.linear.y  # flipped: left/right was reversed
        self.wz = msg.angular.z

    def clamp(self, v):
        m = self.max_servo_speed
        return max(-m, min(m, v))

    def write_speeds(self, speeds):
        """speeds = (fl, fr, rl, rr) signed servo units, direction already applied."""
        if self.use_sync_write:
            self.sync_speed.clearParam()
            for mid, s in zip(self.motor_ids, speeds):
                a = min(abs(int(s)), MAX_SPEED)
                lo = self.servo.sts_lobyte(a)
                hi = self.servo.sts_hibyte(a)
                if s < 0:
                    hi |= 0x80
                self.sync_speed.addParam(mid, [lo, hi])
            if self.sync_speed.txPacket() == COMM_SUCCESS:
                return
            self.get_logger().warn("[BUS]: sync write failed, using Rotate()",
                                    throttle_duration_sec=2.0)
        for mid, s in zip(self.motor_ids, speeds):
            self.servo.Rotate(mid, s)

        def stop_all(self):
        self.write_speeds((0, 0, 0, 0))
        self.last_speeds = (0, 0, 0, 0)
        self.moving = False

        def control_loop(self):
        now = self.get_clock().now()
        elapsed = (now - self.last_cmd_time).nanoseconds / 1e9

        try:
            if elapsed > self.cmd_timeout_sec:
                if self.moving:
                    self.stop_all()
            else:
                k = self.lx + self.ly
                fl = self.vx - self.vy - k * self.wz
                fr = self.vx + self.vy + k * self.wz
                rl = self.vx + self.vy - k * self.wz
                rr = self.vx - self.vy + k * self.wz

                fl_s = self.fl_dir * self.clamp(int((fl / self.wheel_radius) * self.speed_scale))
                fr_s = self.fr_dir * self.clamp(int((fr / self.wheel_radius) * self.speed_scale))
                rl_s = self.rl_dir * self.clamp(int((rl / self.wheel_radius) * self.speed_scale))
                rr_s = self.rr_dir * self.clamp(int((rr / self.wheel_radius) * self.speed_scale))
                speeds = (fl_s, fr_s, rl_s, rr_s)

                if speeds != self.last_speeds:
                    self.write_speeds(speeds)
                    self.last_speeds = speeds
                self.moving = any(speeds)
        except Exception as e:
            self.get_logger().error(f"[BUS]: write failed: {e}", throttle_duration_sec=2.0)

        self.update_odometry(now)   # always runs, even when stopped

        def update_odometry(self, now):
        dt = (now - self.last_odom_time).nanoseconds / 1e9
        self.last_odom_time = now
        if dt <= 0.0 or dt > 1.0:
            return

        sp = self.last_speeds or (0, 0, 0, 0)
        to_ms = (2.0 * math.pi / STEPS_PER_REV) * self.wheel_radius
        fl = sp[0] * self.fl_dir * to_ms
        fr = sp[1] * self.fr_dir * to_ms
        rl = sp[2] * self.rl_dir * to_ms
        rr = sp[3] * self.rr_dir * to_ms

        k = self.lx + self.ly
        vx = (fl + fr + rl + rr) / 4.0
        vy = -((-fl + fr + rl - rr) / 4.0)       # undo the vy flip from cmd_vel_callback
        wz = (-fl + fr - rl + rr) / (4.0 * k)

        yaw_mid = self.yaw + 0.5 * wz * dt
        self.x += (vx * math.cos(yaw_mid) - vy * math.sin(yaw_mid)) * dt
        self.y += (vx * math.sin(yaw_mid) + vy * math.cos(yaw_mid)) * dt
        self.yaw += wz * dt

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.angular.z = wz

        pose_cov = [0.0] * 36
        twist_cov = [0.0] * 36
        for i, v in zip((0, 7, 14, 21, 28, 35), (0.05, 0.05, 1e6, 1e6, 1e6, 0.2)):
            pose_cov[i] = v
        for i, v in zip((0, 7, 14, 21, 28, 35), (0.01, 0.04, 1e6, 1e6, 1e6, 0.1)):
            twist_cov[i] = v
        msg.pose.covariance = pose_cov
        msg.twist.covariance = twist_cov
        self.odom_pub.publish(msg)

    def publish_telemetry(self):
        # Don't hog the serial bus while driving
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if self.moving or elapsed < 1.0:
            return

        data = []
        try:
            for mid in self.motor_ids:
                v = self.servo.ReadVoltage(mid)
                c = self.servo.ReadCurrent(mid)
                t = self.servo.ReadTemperature(mid)
                data.extend([
                    v if v is not None else 0.0,
                    c if c is not None else 0.0,
                    float(t) if t is not None else 0.0,
                ])
        except Exception as e:
            self.get_logger().warn(f"[TELEMETRY]: read failed: {e}")
            return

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