# Autonomous Ground Vehicle (AGV) Central Mission & Perception Hub

An integrated, four-tab hardware mission control, SLAM mapping, and perception dashboard built with **React (Vite)** and **ROS 2 Humble**, designed for the Jetson Orin Nano, RPLidar C1, Mecanum base, and Intel RealSense D435i.

---

## Architecture Overview

```
Software/Dashboard/
├── dashboard_backend.py      # Unified Python HTTP REST & MJPEG Perception backend service
├── start_backend.sh          # Environment auto-detect launcher (sources ROS 2 & activates .venv)
├── dist/                     # Pre-built production single-page application
├── package.json              # React 19, Vite 6, ROSLIB v2
├── src/
│   ├── components/
│   │   ├── ExplorationTab.jsx     # Tab 1: Frontier SLAM, Map Saver/Loader, Occupancy Grid
│   │   ├── PersonFinderTab.jsx    # Tab 2: InsightFace Enrollment & Autonomous Person Search
│   │   ├── TeleopTab.jsx          # Tab 3: Holonomic Mecanum D-Pad, strafe & keyboard control
│   │   └── MotionTestTab.jsx      # Tab 4: Automated motion test suite & encoder telemetry
│   ├── App.jsx                    # Root component with tab switcher & rosbridge manager
│   ├── App.css                    # Modern glassmorphism dark-mode stylesheet
│   └── main.jsx
├── index.html
└── README.md
```

---

## Features

### Tab 1: Autonomous Frontier Exploration & SLAM
- **One-Click Launch**: Launches `real_navigation_with_slam.launch.py` (SLAM Toolbox + Nav2) and `real_explore.launch.py` (Frontier exploration).
- **Pause & Resume**: Remotely pause or resume exploration on `/explore/resume`.
- **Live Occupancy Grid Map**: Real-time canvas rendering of `/map` with dimensions and resolution.
- **Integrated Map Saver**: Enter map name (e.g. `hallway_map`) and click **💾 Save Map** (executes `map_saver_cli` to `~/jetbot/maps/`).
- **Map Directory Browser**: Lists all saved `.yaml` maps in `~/jetbot/maps/` with file sizes and timestamps.
- **Robot Telemetry**: Live metric coordinates ($X$, $Y$), Heading orientation (°), and linear speed ($m/s$).

### Tab 2: Person Finder & Reference Face Hub
- **Reference Face Management**:
  - Enrolls person by name directly into `~/jetbot/Bot/Software/Segmentation_Model/reference_faces/`.
  - Supports file upload (`.jpg`, `.png`, `.webp`) or instant snapshot from the RealSense camera.
  - Automatically computes 512-D ArcFace (`buffalo_l`) embeddings.
  - Gallery cards displaying enrolled faces with deletion capabilities.
- **Autonomous Person Search Mission Runner**:
  - Dropdown selector to choose any static map from `~/jetbot/maps/` (e.g. `my_new_map.yaml`).
  - Configurable search parameters: Grid spacing ($m$), Wall clearance ($m$), Initial spin angle (rad), and Corner-only spins.
  - One-click launch runs `real_navigation.launch.py`, `person_finder_node.py` (in `.venv`), and `map_search_navigator.py`.
- **Target Spotted Alert Banner**:
  - Displays instant glowing green alert when target person is spotted with 3D coordinates.
  - Verifies permanent static TF `target_<name>_final` is latched on the map.
- **Live Video Streams**:
  - Annotated MJPEG stream with colored bounding boxes (green for match, red for unknown), names, and 3D metric coordinates ($X, Y, Z$ in meters).
  - Aligned metric depth colormap view.
- **Live Process Console**: Real-time terminal output from navigation and perception nodes.

### Tab 3: Mecanum Teleop & Override
- **Holonomic Motion Pad**:
  - Forward, Reverse
  - Lateral Strafe Left, Lateral Strafe Right (true Mecanum sideways drive)
  - Diagonals (NW, NE, SW, SE)
  - Turn In-Place (Left CCW / Right CW)
- **Large Central STOP Button**: Emergency zero-velocity publish.
- **Velocity Sliders**: Adjust Linear Velocity ($0.05$ to $0.50$ m/s) and Angular Velocity ($0.10$ to $1.00$ rad/s).
- **Keyboard Teleop**: Full WASD navigation (`W`/`S` = drive, `A`/`D` = strafe, `Q`/`E` = turn, `Space` = stop).

### Tab 4: Motion Calibration & Testing
- **Quick One-Click Test Presets**:
  - Drive Forward (0.5m, 1.0m)
  - Drive Backward (0.5m, 1.0m)
  - Strafe Left / Right (0.5m)
  - Rotate In-Place (180°, 360°)
  - 1.0m Square Box Pattern
- **Custom Parameters**: Select displacement or angle and run.
- **Live Encoder Terminal**: Displays real-time odometry displacement, encoder ticks, and IMU yaw from `motion_test.py`.

---

## Quick Start

### Step 1: Start the Backend Service
Run from the Jetson:
```bash
cd ~/jetbot/Bot/Software/Dashboard
./start_backend.sh
```
This starts the backend on `http://0.0.0.0:5001`. It automatically:
- Sources ROS 2 Humble and the workspace overlay.
- Uses `Segmentation_Model/.venv` (with InsightFace, ONNX Runtime, CUDA, and OpenCV).
- Serves the compiled dashboard directly on `http://<jetson-ip>:5001`!

### Step 2: Open the Dashboard
Open your web browser (on the robot or any laptop on the same network):
```
http://<jetson-ip>:5001
```

*(Optional)* If developing or editing the React frontend:
```bash
cd ~/jetbot/Bot/Software/Dashboard
npm run dev
```
Open `http://<jetson-ip>:5173`.
