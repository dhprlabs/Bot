# 🤖 Robot ROS2 Software — Source Overview

> **ROS2 Workspace** | 5 Packages | Gazebo Simulation · Navigation · Sensing · Motor Control · Autonomous Exploration

This workspace contains all ROS2 packages for the Final Year Project robot. The robot is a **differential-drive mobile platform** capable of autonomous SLAM-based mapping, Nav2 navigation, frontier-based exploration, real-time LiDAR scanning, depth camera streaming, and hardware servo motor control.

---

## 📁 Package Structure

```
src/
├── explore/                  # Autonomous frontier exploration (C++)
├── intel_realsense_d435i/    # RGB-D camera + IMU driver (Python)
├── rp_lidar_c1/              # RPLidar C1 laser scanner driver (C++)
├── servo_motor/              # ST3215 servo motor driver (Python)
└── virtual_lab/              # Gazebo simulation environment (URDF/Launch)
```

---

## 📦 Module 1 — `explore` (Autonomous Frontier Exploration)

**Type:** ROS2 C++ Package  
**Node:** `explore_node`  
**Language:** C++17

### What It Does
This package implements **frontier-based autonomous exploration**. The robot autonomously discovers unknown regions of its environment by finding frontiers — boundaries between known free space and unknown space — and navigating to them using Nav2's `NavigateToPose` action server.

### How It Works

```
┌─────────────────────────────────────────────────────┐
│                   Explore Node                      │
│                                                     │
│  Costmap2D  ──► FrontierSearch ──► Sort by Cost     │
│                      │                              │
│              Pick best frontier                     │
│                      │                              │
│           Nav2 NavigateToPose Action Client         │
│                      │                              │
│         Robot navigates → frontier reached          │
│                      │                              │
│              Repeat until map complete              │
└─────────────────────────────────────────────────────┘
```

### Key Components

| File | Purpose |
|------|---------|
| [`src/explore.cpp`](explore/src/explore.cpp) | Main node — frontier selection, goal dispatch, blacklisting |
| [`src/frontier_search.cpp`](explore/src/frontier_search.cpp) | Frontier detection algorithm on costmap |
| [`src/costmap_client.cpp`](explore/src/costmap_client.cpp) | Interface to Nav2 costmap |
| [`include/explore/explore.h`](explore/include/explore/explore.h) | Class declarations |
| [`config/params.yaml`](explore/config/params.yaml) | Tunable exploration parameters |
| [`launch/explore.launch.py`](explore/launch/explore.launch.py) | Launch file |

### ROS2 Topics & Actions

| Interface | Type | Direction | Description |
|-----------|------|-----------|-------------|
| `explore/resume` | `std_msgs/Bool` | Subscribe | Start (`true`) or stop (`false`) exploration |
| `explore/frontiers` | `visualization_msgs/MarkerArray` | Publish | Visual markers of detected frontiers |
| `navigate_to_pose` | Nav2 Action | Client | Sends navigation goals to Nav2 |

### Configuration Parameters (`params.yaml`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `planner_frequency` | `0.15` Hz | How often to recompute frontiers |
| `progress_timeout` | `20.0` s | Blacklist frontier if no progress |
| `potential_scale` | `4.0` | Cost weight for distance to frontier |
| `gain_scale` | `2.0` | Cost weight for frontier size/gain |
| `min_frontier_size` | `0.5` m | Minimum frontier size to consider |
| `return_to_init` | `true` | Return to start when exploration ends |
| `visualize` | `true` | Publish frontier markers |

### Frontier Blacklisting
If the robot gets stuck at a frontier (no progress for `progress_timeout` seconds), that goal is added to a **blacklist** and a new frontier is selected. This prevents infinite loops.

---

## 📦 Module 2 — `intel_realsense_d435i` (Depth Camera Driver)

**Type:** ROS2 Python Package  
**Nodes:** `video_stream_node`, `imu_node` (stub)  
**Language:** Python 3

### What It Does
Interfaces with the **Intel RealSense D435i** RGB-D camera. Streams both colour and raw 16-bit depth frames to ROS2 topics for use by downstream nodes (object detection models, point cloud generation, obstacle avoidance).

### How It Works

```
Intel RealSense D435i Hardware
         │
    pyrealsense2 SDK
         │
   ┌─────┴──────┐
   │ VideoStream │  ← Background capture thread (blocking wait_for_frames)
   │    Node     │
   └─────┬──────┘
         │
   ┌─────┴─────────────────────┐
   │  Align depth → color       │  ← Spatial alignment
   └─────┬──────────┬──────────┘
         │          │
  camera/color   camera/depth
  /image_raw    /image_rect_raw
  (bgr8)         (16UC1, mm)
```

### Key Components

| File | Purpose |
|------|---------|
| [`intel_realsense_d435i/video_stream.py`](intel_realsense_d435i/intel_realsense_d435i/video_stream.py) | Main camera node — init, capture loop, publishers |
| [`intel_realsense_d435i/imu.py`](intel_realsense_d435i/intel_realsense_d435i/imu.py) | IMU node (planned/stub) |

### ROS2 Topics Published

| Topic | Message Type | Description |
|-------|-------------|-------------|
| `camera/color/image_raw` | `sensor_msgs/Image` (bgr8) | Live colour camera feed |
| `camera/depth/image_rect_raw` | `sensor_msgs/Image` (16UC1) | Raw depth in millimetres |
| `camera/depth/image_colorized` | `sensor_msgs/Image` (bgr8) | Colourised depth (optional, disabled by default) |

### Design Decisions

- **Background thread** (`capture_loop`) uses `wait_for_frames()` (blocking) instead of a ROS timer. This ensures the loop runs at the camera's true hardware frame rate (30 FPS) with zero timer drift.
- **BEST_EFFORT QoS** with `depth=1` — always delivers the freshest frame; old frames are dropped rather than queued. Critical for real-time AI model input.
- **Auto-exposure priority disabled** — prevents the camera from secretly dropping below 30 FPS in low light.
- **Depth-to-color alignment** — every depth frame is spatially aligned to the colour frame before publishing, so pixels correspond correctly.

### Configuration (in-code, `video_stream.py`)

| Parameter | Value | Notes |
|-----------|-------|-------|
| `frame_width` | 640 | px |
| `frame_height` | 480 | px |
| `frame_fps` | 30 | FPS |
| `publish_colorized_depth` | `False` | Set `True` only for debugging |

---

## 📦 Module 3 — `rp_lidar_c1` (LiDAR Driver)

**Type:** ROS2 C++ Package  
**Node:** `sllidar_node`  
**Language:** C++17 + SLLIDAR C SDK

### What It Does
Drives the **RPLidar C1** 360° laser range scanner. Reads raw scan measurements from the hardware, converts them to ROS2 `LaserScan` messages, and publishes them for SLAM, Nav2 costmap, and obstacle detection.

### How It Works

```
RPLidar C1 Hardware (USB Serial / TCP / UDP)
         │
   SLLIDAR C++ SDK (sl_lidar.h)
         │
   ┌─────┴────────────────────┐
   │       SLlidarNode         │
   │                           │
   │  work_loop():             │
   │  1. Init & health check   │
   │  2. Start motor + scan    │
   │  3. grabScanDataHq()      │
   │  4. ascendScanData()      │
   │  5. publish_scan()        │
   └─────┬────────────────────┘
         │
       /scan
  (sensor_msgs/LaserScan)
```

### Key Components

| File | Purpose |
|------|---------|
| [`src/sllidar_node.cpp`](rp_lidar_c1/src/sllidar_node.cpp) | Main ROS2 node — scan loop & publishing |
| [`src/sllidar_client.cpp`](rp_lidar_c1/src/sllidar_client.cpp) | SDK channel creation utilities |
| [`sdk/`](rp_lidar_c1/sdk/) | SLAMTEC SLLIDAR SDK (cross-platform: Linux, Windows, macOS) |

### ROS2 Interfaces

| Interface | Type | Description |
|-----------|------|-------------|
| `/scan` | `sensor_msgs/LaserScan` | 360° laser scan data |
| `stop_motor` | `std_srvs/Empty` (Service) | Stop the spinning motor |
| `start_motor` | `std_srvs/Empty` (Service) | Restart the motor and scan |

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `channel_type` | `"serial"` | `"serial"` / `"tcp"` / `"udp"` |
| `serial_port` | `/dev/ttyUSB0` | USB serial device path |
| `serial_baudrate` | `1000000` | 1M baud for C1 |
| `frame_id` | `"laser_frame"` | TF frame for scan messages |
| `inverted` | `false` | Flip scan direction |
| `angle_compensate` | `false` | Interpolate missing angle gaps |
| `scan_frequency` | `10` Hz | Motor spin rate |

### SDK Architecture
The embedded SDK supports three channel backends:
- **Serial** (USB) — primary for physical hardware
- **TCP** — network-connected LiDAR
- **UDP** — low-latency network alternative

---

## 📦 Module 4 — `servo_motor` (ST3215 Servo Driver)

**Type:** ROS2 Python Package  
**Node:** `driver_node`  
**Language:** Python 3

### What It Does
Controls the robot's two **ST3215 serial bus servo motors** (differential drive — left and right wheels). Subscribes to `/cmd_vel` velocity commands and translates them into servo speed commands over a serial bus. Also publishes motor telemetry (voltage, current, temperature) at 1 Hz.

### How It Works

```
Nav2 / Teleop / Joystick
         │
      /cmd_vel
  (geometry_msgs/Twist)
         │
   ┌─────┴────────────────────────┐
   │        DriverNode             │
   │                               │
   │  linear.x × speed_scale       │
   │                               │
   │  left_speed  = +target_speed  │
   │  right_speed = -target_speed  │
   │       (mirrored for DiffDrive)│
   └─────┬──────────────┬─────────┘
         │              │
   ST3215 Left     ST3215 Right
   (Servo ID 1)   (Servo ID 2)
         │              │
        Serial Bus (/dev/ttyACM0)
         │
   ┌─────┴────────────┐
   │  Telemetry @ 1Hz  │──► /telemetry (Float32MultiArray)
   │  V, I, T per motor│    [v1, c1, t1, v2, c2, t2]
   └──────────────────┘
```

### Key Components

| File | Purpose |
|------|---------|
| [`servo_motor/driver_node.py`](servo_motor/servo_motor/driver_node.py) | ROS2 node — `/cmd_vel` subscriber, telemetry publisher |
| [`servo_motor/st3215.py`](servo_motor/servo_motor/st3215.py) | Full ST3215 servo SDK (ping, read, write, rotate, tare) |
| [`servo_motor/protocol_packet_handler.py`](servo_motor/servo_motor/protocol_packet_handler.py) | Serial protocol framing |
| [`servo_motor/port_handler.py`](servo_motor/servo_motor/port_handler.py) | Serial port open/close |
| [`servo_motor/group_sync_write.py`](servo_motor/servo_motor/group_sync_write.py) | Sync write to multiple servos simultaneously |
| [`servo_motor/group_sync_read.py`](servo_motor/servo_motor/group_sync_read.py) | Sync read from multiple servos |
| [`servo_motor/values.py`](servo_motor/servo_motor/values.py) | Register map constants (addresses, limits, error codes) |

### ROS2 Interfaces

| Interface | Type | Direction | Description |
|-----------|------|-----------|-------------|
| `/cmd_vel` | `geometry_msgs/Twist` | Subscribe | Linear velocity commands |
| `/telemetry` | `std_msgs/Float32MultiArray` | Publish | `[v1, c1, t1, v2, c2, t2]` — voltage(V), current(mA), temp(°C) per motor |

### ST3215 Servo Capabilities (via `st3215.py`)

| Method | Description |
|--------|-------------|
| `Rotate(id, speed)` | Continuous rotation (speed: −3400 to +3400 steps/s) |
| `MoveTo(id, position)` | Absolute position (0–4095) with speed/acc control |
| `ReadVoltage(id)` | Read supply voltage in V |
| `ReadCurrent(id)` | Read current in mA |
| `ReadTemperature(id)` | Read temperature in °C |
| `ReadStatus(id)` | Fault bits: Voltage, Sensor, Temperature, Current, Angle, Overload |
| `TareServo(id)` | Auto-calibrate — finds physical limits, sets new zero |
| `ChangeId(id, new_id)` | Change servo bus address |
| `PingServo(id)` | Check if servo responds |
| `ListServos()` | Scan bus for all connected servos (0–253) |

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `port` | `/dev/ttyACM0` | Serial port for servo bus |
| `left_motor_id` | `1` | Bus ID of left wheel servo |
| `right_motor_id` | `2` | Bus ID of right wheel servo |
| `max_speed_scale` | `1500` | Maps 1.0 m/s → 1500 steps/s |

### Graceful Shutdown
On node destruction, both motors are commanded to speed 0 and torque-disabled before the serial port closes — preventing motor runaway on crash.

---

## 📦 Module 5 — `virtual_lab` (Gazebo Simulation Environment)

**Type:** ROS2 CMake Package  
**Language:** XML / URDF Xacro / Python (launch)

### What It Does
Provides the complete **Gazebo Ignition simulation** environment for the robot: robot model (URDF), pre-built worlds, pre-saved maps, navigation configuration, and a full suite of launch files for simulation, SLAM, localization, and autonomous navigation.

### Robot Description (URDF)

The robot `mogi_bot` is a differential-drive robot defined in [`urdf/mogi_bot.urdf.xacro`](virtual_lab/urdf/mogi_bot.urdf.xacro):

| Link | Description |
|------|-------------|
| `base_footprint` | Ground reference frame |
| `base_link` | Main chassis (15 kg, 0.4×0.2×0.1 m box) |
| `left_wheel` | Continuous joint, 5 kg, 0.1 m radius |
| `right_wheel` | Continuous joint, 5 kg, 0.1 m radius |
| `lidar_link` | Fixed at 0.15 m above base — mounts LiDAR sensor |
| `imu_link` | Fixed at base_link origin — mounts IMU |

Front & rear caster spheres (radius 0.05 m) provide passive rolling support.

### Simulation Worlds

| World File | Description |
|-----------|-------------|
| `worlds/room_with_cones.sdf` | Indoor room with traffic cones (default) |
| `worlds/nav.sdf` | Navigation test environment |
| `worlds/world.sdf` | Basic empty world |

### Pre-saved Maps

| Map | Description |
|-----|-------------|
| `maps/room_with_cones.yaml` | Occupancy grid for cone room |
| `maps/industrial_warehouse.yaml` | Industrial warehouse layout |
| `maps/mogi_bot_map.yaml` | General purpose map |

### Launch Files

| Launch File | What It Starts |
|------------|---------------|
| `spawn_robot.launch.py` | Gazebo world + robot spawner + ROS-Gz bridge + RViz |
| `mapping.launch.py` | SLAM Toolbox (online async) + RViz |
| `navigation.launch.py` | AMCL localisation + Nav2 navigation + RViz |
| `navigation_with_slam.launch.py` | SLAM + Nav2 combined (no pre-built map needed) |
| `localization.launch.py` | AMCL only (uses pre-saved map) |
| `joystick.launch.py` | Joystick teleop controller |
| `display.launch.xml` | RViz-only robot model viewer |
| `world.launch.xml` | Gazebo world spawner |

### ROS-Gazebo Bridge Topics (gz_bridge.yaml)
The `ros_gz_bridge` node bridges Ignition Gazebo topics to ROS2:
- `/cmd_vel` (ROS→Gz)  
- `/scan` (Gz→ROS)  
- `/odom` (Gz→ROS)  
- `/camera/image` (Gz→ROS via `ros_gz_image`)  
- `/imu` (Gz→ROS)  
- `/clock` (Gz→ROS, sim time)

### Typical Launch Workflows

```bash
# 1. Spawn robot in simulation
ros2 launch virtual_lab spawn_robot.launch.py

# 2. Build a map with SLAM
ros2 launch virtual_lab mapping.launch.py

# 3. Navigate with existing map
ros2 launch virtual_lab navigation.launch.py

# 4. Navigate + SLAM simultaneously
ros2 launch virtual_lab navigation_with_slam.launch.py

# 5. Add autonomous exploration
ros2 launch explore explore.launch.py
```

---

## 🔗 System Architecture — How All 5 Modules Interconnect

```
┌─────────────────────────────────────────────────────────────────────┐
│                         ROS2 Network                                │
│                                                                     │
│  ┌──────────────┐    /scan    ┌──────────────────────────────────┐  │
│  │ rp_lidar_c1  │──────────► │                                  │  │
│  │ (LiDAR node) │            │     virtual_lab / Nav2 Stack      │  │
│  └──────────────┘            │                                  │  │
│                              │  SLAM ──► /map ──► AMCL          │  │
│  ┌──────────────┐  /camera   │  Nav2 ──► /cmd_vel               │  │
│  │ intel_       │──────────► │  Costmap ──► /costmap            │  │
│  │ realsense_   │  /depth    │                                  │  │
│  │ d435i        │            └──────────────┬───────────────────┘  │
│  └──────────────┘                           │ /cmd_vel              │
│                                             ▼                       │
│  ┌──────────────┐  /explore   ┌─────────────────────┐              │
│  │   explore    │──────────── │    servo_motor       │              │
│  │ (Frontier    │  /resume    │   (DriverNode)       │              │
│  │  Explorer)   │             │                      │              │
│  └──────────────┘             │  ST3215 Left/Right   │              │
│                               │  Servos (Serial Bus) │              │
│                               └─────────────────────┘              │
│                                             │ /telemetry            │
│                                             ▼                       │
│                                    Motor Health Data                │
└─────────────────────────────────────────────────────────────────────┘
```

### Data Flow Summary

| Data | Producer | Consumer |
|------|----------|----------|
| `/scan` (LaserScan) | `rp_lidar_c1` | Nav2 Costmap, SLAM Toolbox, `explore` |
| `/camera/color/image_raw` | `intel_realsense_d435i` | Object detection, visual odometry |
| `/camera/depth/image_rect_raw` | `intel_realsense_d435i` | Obstacle avoidance, point cloud |
| `/map` (OccupancyGrid) | SLAM Toolbox | Nav2, `explore` frontier search |
| `/cmd_vel` (Twist) | Nav2 / Joystick / Teleop | `servo_motor` driver node |
| `/telemetry` (Float32MultiArray) | `servo_motor` | Monitoring dashboard / UI |
| `navigate_to_pose` (Action) | `explore` | Nav2 action server |

---

## ⚙️ Build Instructions

```bash
# Navigate to workspace root (one level above src/)
cd /path/to/ros_workspace

# Install dependencies
rosdep install --from-paths src --ignore-src -r -y

# Build all packages
colcon build --symlink-install

# Source the workspace
source install/setup.bash
```

### Dependencies

| Package | Used By |
|---------|---------|
| `rclpy`, `rclcpp` | All packages |
| `nav2_msgs`, `nav2_bringup` | `explore`, `virtual_lab` |
| `nav2_costmap_2d` | `explore` |
| `slam_toolbox` | `virtual_lab` (mapping) |
| `pyrealsense2` | `intel_realsense_d435i` |
| `cv_bridge`, `numpy` | `intel_realsense_d435i` |
| `ros_gz_bridge`, `ros_gz_sim` | `virtual_lab` |
| `geometry_msgs`, `sensor_msgs` | All packages |
| `tf2_ros` | `explore`, `virtual_lab` |

---

## 🧪 Testing

Each Python package includes standard ROS2 linting tests under `test/`:
- `test_copyright.py` — license header check
- `test_flake8.py` — PEP8 style linting
- `test_pep257.py` — docstring convention check

The `explore` package includes a C++ unit test in [`test/test_explore.cpp`](explore/test/test_explore.cpp).

```bash
colcon test --packages-select servo_motor intel_realsense_d435i
colcon test-result --verbose
```
