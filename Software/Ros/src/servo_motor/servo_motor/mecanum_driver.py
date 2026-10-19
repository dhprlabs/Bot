#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray

from .st3215 import ST3215
from .group_sync_write import GroupSyncWrite
from .values import STS_GOAL_SPEED_L, MAX_SPEED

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

        # Robot geometry (meters) — used for the rotation term (calibrated for 45° roller scrub)
        self.declare_parameter('wheel_radius', 0.04)      # radius of mecanum wheel
        self.declare_parameter('wheel_base_x', 0.0772)    # effective half distance front/rear
        self.declare_parameter('wheel_base_y', 0.0871)    # effective half distance left/right (k = 0.1643m)

        # speed_scale: servo speed units (steps/sec) per (m/s).
        # Theoretical value for r=0.04m and 4096 steps/rev: 4096 / (2*pi*0.04) = 16297.
        # Set to 0 to auto-compute from wheel_radius and STEPS_PER_REV.
        self.declare_parameter('max_speed_scale', 0)

        # Limits / timing
        self.declare_parameter('max_servo_speed', 3000)   # clamp, ST3215 tops out around here
        self.declare_parameter('control_rate_hz', 20.0)   # how often watchdog/odom runs
        self.declare_parameter('cmd_timeout_sec', 0.3)    # stop if no /cmd_vel for this long
        self.declare_parameter('telemetry_period_sec', 2.0)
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

        self.wheel_circ = 2.0 * math.pi * self.wheel_radius
        self.meters_per_step = self.wheel_circ / STEPS_PER_REV

        cfg_scale = self.get_parameter('max_speed_scale').get_parameter_value().integer_value
        if cfg_scale > 0:
            self.speed_scale = cfg_scale
        else:
            self.speed_scale = int(round(STEPS_PER_REV / self.wheel_circ))
        self.max_servo_speed = self.get_parameter('max_servo_speed').get_parameter_value().integer_value
        control_rate = self.get_parameter('control_rate_hz').get_parameter_value().double_value
        self.cmd_timeout_sec = self.get_parameter('cmd_timeout_sec').get_parameter_value().double_value
        telemetry_period = self.get_parameter('telemetry_period_sec').get_parameter_value().double_value
        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value

        self.motor_ids = [self.fl_id, self.fr_id, self.rl_id, self.rr_id]

        self.get_logger().info(f"[INIT]: mecanum servo driver on port: {port}")

        try:
            self.servo = ST3215(port)
        except Exception as e:
            self.get_logger().error(f"[FAILED]: to open port {port}: {str(e)}")
            raise e

        # Synchronous speed write handler: transmits speeds to all 4 motors in ONE single broadcast packet
        self.speed_sync_write = GroupSyncWrite(self.servo, STS_GOAL_SPEED_L, 2)

        # Continuous speed mode + enable torque on all four servos (configured ONCE)
        for mid in self.motor_ids:
            self.servo.SetMode(mid, 1)
            self.servo.StartServo(mid)

        # Ensure all motors stopped initially
        self.last_speeds = (0, 0, 0, 0)
        self.moving = False
        self.stop_all()

        # Latest command state
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_cmd_time = self.get_clock().now()

        # Odometry state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_odom_time = self.get_clock().now()
        self.last_wheel_positions = None

        # Depth 1: never build up a backlog of old commands
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 1)
        self.telemetry_pub = self.create_publisher(Float32MultiArray, '/telemetry', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom_wheel', 10)

        self.control_timer = self.create_timer(1.0 / control_rate, self.control_loop)
        self.telemetry_timer = self.create_timer(telemetry_period, self.publish_telemetry)
        self.get_logger().info("[LISTENING]: /cmd_vel")

    def clamp(self, v):
        m = self.max_servo_speed
        return max(-m, min(m, v))

    def compute_wheel_speeds(self, vx, vy, wz):
        # Standard mecanum inverse kinematics (wheel linear speed, m/s)
        k = self.lx + self.ly
        fl = vx - vy - k * wz
        fr = vx + vy + k * wz
        rl = vx + vy - k * wz
        rr = vx - vy + k * wz

        # Scale down proportionally if any wheel exceeds max_servo_speed
        max_mps = self.max_servo_speed / float(self.speed_scale)
        max_req = max(abs(fl), abs(fr), abs(rl), abs(rr))
        if max_req > max_mps and max_req > 1e-4:
            scale = max_mps / max_req
            fl *= scale
            fr *= scale
            rl *= scale
            rr *= scale

        # Wheel linear speed -> servo speed units, with per-wheel direction
        fl_speed = self.fl_dir * int(round(fl * self.speed_scale))
        fr_speed = self.fr_dir * int(round(fr * self.speed_scale))
        rl_speed = self.rl_dir * int(round(rl * self.speed_scale))
        rr_speed = self.rr_dir * int(round(rr * self.speed_scale))
        return fl_speed, fr_speed, rl_speed, rr_speed

    def send_motor_speeds(self, fl_speed, fr_speed, rl_speed, rr_speed):
        speeds = (fl_speed, fr_speed, rl_speed, rr_speed)
        if speeds == self.last_speeds:
            return

        # Prepare single broadcast packet for all four motors simultaneously
        self.speed_sync_write.clearParam()
        for mid, spd in zip(self.motor_ids, speeds):
            abs_spd = min(abs(spd), MAX_SPEED)
            lo = abs_spd & 0xFF
            hi = (abs_spd >> 8) & 0xFF
            if spd < 0:
                hi |= (1 << 7)
            self.speed_sync_write.addParam(mid, [lo, hi])

        # Transmit via SyncWrite (broadcast, zero RX waiting, sub-millisecond)
        self.speed_sync_write.txPacket()
        self.servo.portHandler.clearPort()
        self.last_speeds = speeds
        self.moving = any(speeds)

    def stop_all(self):
        self.send_motor_speeds(0, 0, 0, 0)
        self.last_speeds = (0, 0, 0, 0)
        self.moving = False

    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd_time = self.get_clock().now()
        self.vx = msg.linear.x
        self.vy = -msg.linear.y  # flipped: left/right was reversed
        self.wz = msg.angular.z

        # Immediately apply new command so there is zero delay, queueing, or latency
        if abs(self.vx) < 1e-4 and abs(self.vy) < 1e-4 and abs(self.wz) < 1e-4:
            self.stop_all()
        else:
            fl, fr, rl, rr = self.compute_wheel_speeds(self.vx, self.vy, self.wz)
            self.send_motor_speeds(fl, fr, rl, rr)

    def control_loop(self):
        now = self.get_clock().now()
        elapsed = (now - self.last_cmd_time).nanoseconds / 1e9

        # Watchdog: stop immediately if no /cmd_vel received within timeout
        if elapsed > self.cmd_timeout_sec:
            if self.moving:
                self.stop_all()
            self.update_odometry(now)
            return

        self.update_odometry(now)

    def read_wheel_positions(self):
        """Read 4096-step magnetic encoder position from each of the 4 servos."""
        positions = []
        for mid in self.motor_ids:
            try:
                pos = self.servo.ReadPosition(mid)
                positions.append(pos)
            except Exception:
                positions.append(None)
        return positions

    def update_odometry(self, now):
        dt = (now - self.last_odom_time).nanoseconds / 1e9
        self.last_odom_time = now
        if dt <= 0.0 or dt > 1.0:
            return

        current_positions = self.read_wheel_positions()
        valid = (all(p is not None for p in current_positions) and
                 self.last_wheel_positions is not None)

        if valid:
            deltas_m = []
            dirs = [self.fl_dir, self.fr_dir, self.rl_dir, self.rr_dir]
            for curr, last, d in zip(current_positions, self.last_wheel_positions, dirs):
                diff = curr - last
                if diff > 2048:
                    diff -= 4096
                elif diff < -2048:
                    diff += 4096
                deltas_m.append(d * diff * self.meters_per_step)

            self.last_wheel_positions = current_positions

            d_fl, d_fr, d_rl, d_rr = deltas_m
            k = self.lx + self.ly
            dx = ( d_fl + d_fr + d_rl + d_rr) / 4.0
            dy = (-d_fl + d_fr + d_rl - d_rr) / 4.0
            dyaw = (-d_fl + d_fr - d_rl + d_rr) / (4.0 * k)

            vx = dx / dt
            vy = dy / dt
            wz = dyaw / dt
        else:
            if all(p is not None for p in current_positions):
                self.last_wheel_positions = current_positions

            # Fallback to commanded speeds if encoder read is unavailable
            sp = self.last_speeds or (0, 0, 0, 0)
            to_ms = 1.0 / self.speed_scale if self.speed_scale != 0 else 0.0
            fl = sp[0] * self.fl_dir * to_ms
            fr = sp[1] * self.fr_dir * to_ms
            rl = sp[2] * self.rl_dir * to_ms
            rr = sp[3] * self.rr_dir * to_ms

            k = self.lx + self.ly
            vx  = ( fl + fr + rl + rr) / 4.0
            vy  = (-fl + fr + rl - rr) / 4.0
            wz  = (-fl + fr - rl + rr) / (4.0 * k)

            dx = vx * dt
            dy = vy * dt
            dyaw = wz * dt

        yaw_mid = self.yaw + 0.5 * dyaw
        self.x   += dx * math.cos(yaw_mid) - dy * math.sin(yaw_mid)
        self.y   += dx * math.sin(yaw_mid) + dy * math.cos(yaw_mid)
        self.yaw += dyaw

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        msg.twist.twist.linear.x  = vx
        msg.twist.twist.linear.y  = vy
        msg.twist.twist.angular.z = wz

        pose_cov  = [0.0] * 36
        twist_cov = [0.0] * 36
        for i, v in zip((0, 7, 14, 21, 28, 35), (0.05, 0.05, 1e6, 1e6, 1e6, 0.2)):
            pose_cov[i] = v
        for i, v in zip((0, 7, 14, 21, 28, 35), (0.01, 0.04, 1e6, 1e6, 1e6, 0.1)):
            twist_cov[i] = v
        msg.pose.covariance  = pose_cov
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
        self.stop_all()
        for mid in self.motor_ids:
            self.servo.StopServo(mid)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MecanumDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()