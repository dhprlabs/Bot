#!/usr/bin/env python3
"""
Mecanum Robot Automated Motion & Calibration Test Tool.
Performs closed-loop displacement and rotation tests using /cmd_vel and /odom_wheel.

Usage:
    # Interactive menu:
    python3 motion_test.py

    # CLI shortcuts:
    python3 motion_test.py --forward 1.0     # Drive 1.0m (100cm) forward
    python3 motion_test.py --backward 1.0    # Drive 1.0m (100cm) backward
    python3 motion_test.py --strafe 0.5      # Strafe 0.5m left (use -0.5 for right)
    python3 motion_test.py --rotate 360      # Rotate 360° CCW (use -360 for CW)
    python3 motion_test.py --rotate 180      # Rotate 180°
    python3 motion_test.py --square 1.0      # Drive 1.0m square pattern and return home
"""

import sys
import time
import math
import argparse
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class MotionTester(Node):
    def __init__(self, odom_topic='/odom', cmd_topic='/cmd_vel'):
        super().__init__('motion_tester')
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.odom_topic = odom_topic
        self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.has_odom = False

        # Continuous unwrapped angle tracking
        self.last_raw_yaw = None
        self.accumulated_yaw = 0.0
        self.lock = threading.Lock()

    def odom_cb(self, msg: Odometry):
        with self.lock:
            self.current_x = msg.pose.pose.position.x
            self.current_y = msg.pose.pose.position.y
            z = msg.pose.pose.orientation.z
            w = msg.pose.pose.orientation.w
            raw_yaw = 2.0 * math.atan2(z, w)

            if self.last_raw_yaw is not None:
                # Wrap delta to [-pi, +pi]
                diff = raw_yaw - self.last_raw_yaw
                diff = math.atan2(math.sin(diff), math.cos(diff))
                self.accumulated_yaw += diff
            else:
                self.accumulated_yaw = raw_yaw

            self.last_raw_yaw = raw_yaw
            self.current_yaw = raw_yaw
            self.has_odom = True

    def wait_for_odom(self, timeout_sec=2.0):
        start = time.time()
        while not self.has_odom and (time.time() - start) < timeout_sec:
            time.sleep(0.05)
        if not self.has_odom and self.odom_topic == '/odom':
            # Fallback to /odom_wheel if EKF /odom is not active
            self.destroy_subscription(self.odom_sub)
            self.odom_topic = '/odom_wheel'
            print("[INFO] /odom not active, automatically falling back to /odom_wheel...")
            self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)
            start = time.time()
            while not self.has_odom and (time.time() - start) < timeout_sec:
                time.sleep(0.05)
        return self.has_odom

    def stop(self):
        if not rclpy.ok():
            return
        msg = Twist()
        try:
            for _ in range(3):
                self.cmd_pub.publish(msg)
                time.sleep(0.01)
        except Exception:
            pass

    def move_linear(self, target_dist: float, max_speed: float = 0.12, axis: str = 'x'):
        """
        Move robot along x (forward/back) or y (strafe) by target_dist meters.
        target_dist can be positive or negative.
        """
        if not self.wait_for_odom():
            self.get_logger().error("No odometry received! Is mecanum_driver running?")
            return False

        with self.lock:
            start_x = self.current_x
            start_y = self.current_y

        sign = 1.0 if target_dist >= 0 else -1.0
        target_mag = abs(target_dist)
        axis_name = "Forward" if (axis == 'x' and sign > 0) else \
                    "Backward" if (axis == 'x' and sign < 0) else \
                    "Strafe Left" if (axis == 'y' and sign > 0) else "Strafe Right"

        print(f"\n>>> Moving {axis_name}: target = {target_mag:.3f} m ({target_mag*100:.1f} cm)")
        rate = 20.0  # Hz
        dt = 1.0 / rate

        while rclpy.ok():
            with self.lock:
                cx = self.current_x
                cy = self.current_y

            dist_moved = math.hypot(cx - start_x, cy - start_y)
            remaining = target_mag - dist_moved

            if remaining <= 0.005:  # 5 mm tolerance
                break

            # Smooth deceleration ramp in the final 10 cm
            speed = max_speed
            if remaining < 0.10:
                speed = max(0.04, max_speed * (remaining / 0.10))

            cmd = Twist()
            if axis == 'x':
                cmd.linear.x = sign * speed
            else:
                cmd.linear.y = sign * speed
            self.cmd_pub.publish(cmd)

            print(f"\r  Progress: {dist_moved*100:6.1f} / {target_mag*100:.1f} cm (remaining: {remaining*100:5.1f} cm)  ", end='', flush=True)
            time.sleep(dt)

        self.stop()
        time.sleep(0.3)

        with self.lock:
            final_moved = math.hypot(self.current_x - start_x, self.current_y - start_y)
        error_cm = (final_moved - target_mag) * 100.0
        print(f"\n[DONE] Traveled: {final_moved:.3f} m ({final_moved*100:.1f} cm). Error: {error_cm:+.1f} cm\n")
        return True

    def rotate_angle(self, target_deg: float, max_rate: float = 0.6):
        """
        Rotate robot in place by target_deg degrees.
        Positive = Counter-Clockwise (CCW), Negative = Clockwise (CW).
        """
        if not self.wait_for_odom():
            self.get_logger().error("No odometry received! Is mecanum_driver running?")
            return False

        with self.lock:
            start_yaw_accum = self.accumulated_yaw

        target_rad = math.radians(target_deg)
        sign = 1.0 if target_deg >= 0 else -1.0
        target_mag = abs(target_rad)
        direction_name = "Counter-Clockwise (CCW)" if sign > 0 else "Clockwise (CW)"

        print(f"\n>>> Rotating {direction_name}: target = {abs(target_deg):.1f}°")
        rate = 20.0
        dt = 1.0 / rate

        while rclpy.ok():
            with self.lock:
                rot_done = abs(self.accumulated_yaw - start_yaw_accum)

            remaining = target_mag - rot_done
            if remaining <= math.radians(0.8):  # ~0.8 degree tolerance
                break

            # Smooth deceleration ramp in the final 20 degrees
            rot_speed = max_rate
            ramp_thresh = math.radians(20.0)
            if remaining < ramp_thresh:
                rot_speed = max(0.15, max_rate * (remaining / ramp_thresh))

            cmd = Twist()
            cmd.angular.z = sign * rot_speed
            self.cmd_pub.publish(cmd)

            print(f"\r  Progress: {math.degrees(rot_done):6.1f}° / {abs(target_deg):.1f}° (remaining: {math.degrees(remaining):5.1f}°)  ", end='', flush=True)
            time.sleep(dt)

        self.stop()
        time.sleep(0.3)

        with self.lock:
            final_rot = math.degrees(abs(self.accumulated_yaw - start_yaw_accum))
        error_deg = final_rot - abs(target_deg)
        print(f"\n[DONE] Rotated: {final_rot:.1f}°. Error: {error_deg:+.1f}°\n")
        return True

    def square_loop(self, side_m: float = 1.0):
        """Execute a 4-leg square loop and check return-to-home accuracy."""
        print(f"\n=== SQUARE LOOP TEST ({side_m:.2f}m x {side_m:.2f}m) ===")
        if not self.wait_for_odom():
            return False

        with self.lock:
            home_x = self.current_x
            home_y = self.current_y
            home_yaw = math.degrees(self.current_yaw)

        print(f"Starting Pose: X={home_x:+.3f}m, Y={home_y:+.3f}m, Yaw={home_yaw:+.1f}°\n")

        for side in range(1, 5):
            print(f"--- Side {side}/4 ---")
            self.move_linear(side_m, max_speed=0.12, axis='x')
            time.sleep(0.5)
            self.rotate_angle(90.0, max_rate=0.5)
            time.sleep(0.5)

        with self.lock:
            end_x = self.current_x
            end_y = self.current_y
            end_yaw = math.degrees(self.current_yaw)

        dx = end_x - home_x
        dy = end_y - home_y
        drift = math.hypot(dx, dy)
        yaw_err = math.atan2(math.sin(math.radians(end_yaw - home_yaw)), math.cos(math.radians(end_yaw - home_yaw)))

        print("=== SQUARE LOOP RESULTS ===")
        print(f"Final Pose: X={end_x:+.3f}m, Y={end_y:+.3f}m, Yaw={end_yaw:+.1f}°")
        print(f"Total Return-to-Home Drift: {drift*100:.1f} cm (dX={dx*100:+.1f}cm, dY={dy*100:+.1f}cm)")
        print(f"Final Yaw Error: {math.degrees(yaw_err):+.1f}°\n")


def interactive_menu(tester: MotionTester):
    while rclpy.ok():
        print(f"""
=====================================================
          MECANUM ROBOT MOTION TEST TOOL
          Tracking: [{tester.odom_topic}]
=====================================================
  [1] Move Forward 100 cm (1.0 m)
  [2] Move Backward 100 cm (1.0 m)
  [3] Strafe Left 50 cm
  [4] Strafe Right 50 cm
  [5] Rotate 360° Counter-Clockwise (CCW)
  [6] Rotate 360° Clockwise (CW)
  [7] Rotate 180°
  [8] Custom Move (enter meters)
  [9] Custom Rotation (enter degrees)
  [0] Square Loop Test (1.0m x 1.0m)
  [q] Quit
=====================================================""")
        choice = input("Select option [0-9, q]: ").strip()
        if choice == '1':
            tester.move_linear(1.0, max_speed=0.12, axis='x')
        elif choice == '2':
            tester.move_linear(-1.0, max_speed=0.12, axis='x')
        elif choice == '3':
            tester.move_linear(0.5, max_speed=0.10, axis='y')
        elif choice == '4':
            tester.move_linear(-0.5, max_speed=0.10, axis='y')
        elif choice == '5':
            tester.rotate_angle(360.0, max_rate=0.6)
        elif choice == '6':
            tester.rotate_angle(-360.0, max_rate=0.6)
        elif choice == '7':
            tester.rotate_angle(180.0, max_rate=0.5)
        elif choice == '8':
            dist_str = input("Enter distance in meters (e.g. 0.5 or -1.0): ").strip()
            try:
                d = float(dist_str)
                tester.move_linear(d, max_speed=0.12, axis='x')
            except ValueError:
                print("Invalid number.")
        elif choice == '9':
            deg_str = input("Enter rotation in degrees (e.g. 90, -90, 360): ").strip()
            try:
                deg = float(deg_str)
                tester.rotate_angle(deg, max_rate=0.5)
            except ValueError:
                print("Invalid number.")
        elif choice == '0':
            side_str = input("Enter square side in meters [default 1.0]: ").strip()
            side = float(side_str) if side_str else 1.0
            tester.square_loop(side)
        elif choice.lower() in ('q', 'quit', 'exit'):
            break
        else:
            print("Invalid choice.")


def main():
    parser = argparse.ArgumentParser(description="Mecanum Robot Motion Test Script")
    parser.add_argument('--forward', type=float, help='Move forward by X meters')
    parser.add_argument('--backward', type=float, help='Move backward by X meters')
    parser.add_argument('--strafe', type=float, help='Strafe by Y meters (+ left, - right)')
    parser.add_argument('--rotate', type=float, help='Rotate by degrees (+ CCW, - CW)')
    parser.add_argument('--square', type=float, help='Square loop side length in meters')
    parser.add_argument('--odom', type=str, default='/odom', help='Odometry topic (default: /odom, auto-fallback to /odom_wheel)')
    args, unknown = parser.parse_known_args()

    rclpy.init()
    tester = MotionTester(odom_topic=args.odom)

    # Spin ROS node in background thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(tester,), daemon=True)
    spin_thread.start()

    try:
        if args.forward is not None:
            tester.move_linear(args.forward, max_speed=0.12, axis='x')
        elif args.backward is not None:
            tester.move_linear(-args.backward, max_speed=0.12, axis='x')
        elif args.strafe is not None:
            tester.move_linear(args.strafe, max_speed=0.10, axis='y')
        elif args.rotate is not None:
            tester.rotate_angle(args.rotate, max_rate=0.6)
        elif args.square is not None:
            tester.square_loop(args.square)
        else:
            interactive_menu(tester)
    except KeyboardInterrupt:
        print("\n[INFO] Stopped by user.")
    finally:
        tester.stop()
        tester.destroy_node()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    main()
