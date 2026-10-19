# Mecanum Robot Test & Calibration Scripts

This folder contains automated test and calibration tools for the mecanum robot platform.

---

## 1. `echo_yaw.py` — Live Odometry & Heading Monitor

Monitors `/odom_wheel` (or `/odom`) and prints live position, heading in degrees, and speed on a single status line.

### Usage:
```bash
# Monitor raw wheel odometry:
python3 echo_yaw.py

# Monitor EKF fused odometry:
python3 echo_yaw.py /odom
```

---

## 2. `motion_test.py` — Automated Motion & Rotation Tester

Executes closed-loop motion commands via `/cmd_vel` while monitoring `/odom_wheel`. Automatically decelerates as it approaches the target and stops cleanly.

### Interactive Menu Mode:
Simply run:
```bash
python3 motion_test.py
```
This presents an interactive menu:
- `[1]` Move Forward 100 cm (1.0 m)
- `[2]` Move Backward 100 cm (1.0 m)
- `[3]` Strafe Left 50 cm
- `[4]` Strafe Right 50 cm
- `[5]` Rotate 360° Counter-Clockwise (CCW)
- `[6]` Rotate 360° Clockwise (CW)
- `[7]` Rotate 180°
- `[8]` Custom Move (enter meters)
- `[9]` Custom Rotation (enter degrees)
- `[0]` Square Loop Test (1.0m x 1.0m return-to-home test)

### Command-Line Arguments:
You can also run one-shot commands directly from terminal:
```bash
# Drive exactly 1.0 meter (100 cm) forward:
python3 motion_test.py --forward 1.0

# Drive exactly 1.0 meter backward:
python3 motion_test.py --backward 1.0

# Strafe 0.5m left:
python3 motion_test.py --strafe 0.5

# Rotate 360° counter-clockwise:
python3 motion_test.py --rotate 360

# Rotate 360° clockwise:
python3 motion_test.py --rotate -360

# Execute 1.0m square pattern and measure return drift:
python3 motion_test.py --square 1.0
```

---

## Prerequisites
Before running either test script, make sure the robot driver is running:
```bash
ros2 run servo_motor mecanum_driver
# or
ros2 launch robot_bringup bringup.launch.py
```
