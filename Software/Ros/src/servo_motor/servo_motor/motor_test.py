#!/usr/bin/env python3
"""
Motor identification tool.
Spins one motor at a time at low speed so you can visually
identify which wheel/direction each ID controls.

Usage:
    cd ~/jetbot/Bot/Software/Ros/src/servo_motor/servo_motor
    python3 motor_test.py          # uses default port /dev/ttyACM0
    python3 motor_test.py /dev/ttyACM1
"""
import os
import sys
import time
from pathlib import Path

# Add src/servo_motor to sys.path so servo_motor is recognized as a package
pkg_root = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(pkg_root))

from servo_motor.st3215 import ST3215

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
TEST_SPEED = 300   # low speed, safe for identification
SPIN_TIME  = 1.5   # seconds each motor spins

def test_motor(servo, mid, speed):
    servo.Rotate(mid, speed)
    time.sleep(SPIN_TIME)
    servo.Rotate(mid, 0)
    time.sleep(0.3)

def main():
    print(f"Connecting to {PORT}...")
    servo = ST3215(PORT)

    motor_ids = [1, 2, 3, 4]
    for mid in motor_ids:
        servo.SetMode(mid, 1)
        servo.StartServo(mid)

    print("\n=== MOTOR IDENTIFICATION TEST ===")
    print(f"Each motor will spin FORWARD (+{TEST_SPEED}) then BACKWARD (-{TEST_SPEED})")
    print("Note which physical wheel moves and in which direction.\n")

    for mid in motor_ids:
        input(f"[Press Enter] -> Testing motor ID {mid} ...")
        print(f"  Motor {mid}: spinning FORWARD (+{TEST_SPEED})...")
        test_motor(servo, mid, TEST_SPEED)
        print(f"  Motor {mid}: spinning BACKWARD (-{TEST_SPEED})...")
        test_motor(servo, mid, -TEST_SPEED)
        print(f"  Motor {mid}: done.\n")

    print("Stopping all motors.")
    for mid in motor_ids:
        servo.Rotate(mid, 0)
        servo.StopServo(mid)

    print("""
Fill in the table based on what you observed:

ID | Physical wheel | +speed spins wheel...
---|----------------|----------------------
 1 |                |  forward / backward
 2 |                |  forward / backward
 3 |                |  forward / backward
 4 |                |  forward / backward

The correct direction sign (fl_dir / fr_dir / rl_dir / rr_dir):
  Set to +1 if positive speed moves that wheel FORWARD
  Set to -1 if positive speed moves that wheel BACKWARD
""")

if __name__ == '__main__':
    main()
