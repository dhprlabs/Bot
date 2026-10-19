# 🖥️ Robot Dashboard — UI / Frontend / Backend Plan

> **Goal:** Build a real-time web dashboard to monitor and control the robot using data from all 5 ROS2 modules.

---

## 🎯 What the UI Needs to Do

Based on the 5 ROS2 modules, the dashboard must:

| Feature | Data Source (ROS Topic/Module) |
|---------|-------------------------------|
| Live camera feed (colour) | `camera/color/image_raw` → `intel_realsense_d435i` |
| Live depth image | `camera/depth/image_rect_raw` → `intel_realsense_d435i` |
| Interactive map view | `/map` → SLAM Toolbox / Nav2 |
| Robot position on map | `/odom`, `/amcl_pose` |
| LiDAR scan overlay | `/scan` → `rp_lidar_c1` |
| Motor telemetry panel | `/telemetry` → `servo_motor` |
| Manual velocity control | Publish `/cmd_vel` |
| Exploration control | Publish `explore/resume` |
| Navigation goal setting | Send `navigate_to_pose` action |
| System health / logs | ROS2 node status, ROS logs |

---

## 🏗️ Recommended Architecture

```
┌──────────────────────────────────────────────────────────────┐
│                      Browser (React UI)                      │
│                                                              │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐  ┌────────────┐  │
│  │ Camera   │  │  Map +   │  │  Motor   │  │  Controls  │  │
│  │ Stream   │  │  LiDAR   │  │Telemetry │  │  Panel     │  │
│  │ Panel    │  │  Overlay │  │  Panel   │  │            │  │
│  └─────┬────┘  └─────┬────┘  └─────┬────┘  └──────┬─────┘  │
│        └─────────────┴─────────────┴──────────────┘        │
│                         WebSocket / HTTP                     │
└──────────────────────────────────────┬───────────────────────┘
                                       │
┌──────────────────────────────────────┴───────────────────────┐
│                    Backend Server (FastAPI)                   │
│                                                              │
│  ┌────────────────┐  ┌──────────────────┐  ┌─────────────┐  │
│  │  rosbridge or  │  │  MJPEG / WebRTC  │  │  REST API   │  │
│  │  rclpy node    │  │  Image Streamer  │  │  Endpoints  │  │
│  │  (sub/pub)     │  │                  │  │             │  │
│  └────────┬───────┘  └────────┬─────────┘  └─────────────┘  │
│           └──────────────────┘                              │
└──────────────────────────────────────┬───────────────────────┘
                                       │
┌──────────────────────────────────────┴───────────────────────┐
│                      ROS2 Network                            │
│   /scan  /map  /cmd_vel  /telemetry  /camera  /odom  ...    │
└──────────────────────────────────────────────────────────────┘
```

---

## 🛠️ Technology Stack

### Frontend
| Layer | Technology | Reason |
|-------|-----------|--------|
| Framework | **React** (+ Vite) | Component-based, fast HMR, large ecosystem |
| Styling | **Tailwind CSS** | Utility-first, dark theme friendly |
| Map Rendering | **Leaflet.js** or **react-map-gl** | Render occupancy grid + overlays |
| 2D Canvas (LiDAR) | **Konva.js** or HTML5 Canvas | Draw scan points in real time |
| Charts (Telemetry) | **Recharts** or **Chart.js** | Voltage / current / temperature graphs |
| WebSocket client | Native `WebSocket` API | Live data from backend |
| Video Stream | `<img>` MJPEG or `<video>` WebRTC | Camera feed display |
| State Management | **Zustand** (lightweight) | Share robot state across components |
| Joystick control | **nipplejs** | Virtual joystick for `/cmd_vel` |

### Backend
| Layer | Technology | Reason |
|-------|-----------|--------|
| Framework | **FastAPI** (Python) | Async, same language as ROS2 nodes |
| ROS2 Bridge | **rclpy** embedded in FastAPI | Direct topic pub/sub |
| WebSocket | FastAPI WebSockets | Push live data to browser |
| Image streaming | **OpenCV + MJPEG over HTTP** | Low-latency camera stream |
| HTTP REST | FastAPI routes | Commands (start/stop exploration, set goal) |
| CORS | FastAPI middleware | Allow browser → backend requests |

> **Alternative:** Use **rosbridge_suite** (`rosbridge_server`) with **roslibjs** on the frontend. This is simpler but less flexible for custom streaming.

---

## 📐 Phase-by-Phase Implementation Plan

---

### ✅ Phase 1 — Project Setup (Day 1–2)

#### Backend
```bash
# Create Python virtual environment
python -m venv venv
source venv/bin/activate  # or venv\Scripts\activate on Windows

# Install dependencies
pip install fastapi uvicorn websockets opencv-python numpy rclpy
```

**Backend folder structure:**
```
backend/
├── main.py               # FastAPI app entry point
├── ros_node.py           # rclpy node (subscribers + publishers)
├── routers/
│   ├── camera.py         # MJPEG stream endpoint
│   ├── control.py        # /cmd_vel, explore/resume endpoints
│   ├── telemetry.py      # WebSocket for /telemetry
│   └── map.py            # WebSocket for /map + /scan
├── models/
│   └── schemas.py        # Pydantic request/response models
└── requirements.txt
```

#### Frontend
```bash
npm create vite@latest robot-dashboard -- --template react
cd robot-dashboard
npm install tailwindcss @tailwindcss/forms recharts zustand nipplejs
npm install leaflet react-leaflet konva react-konva
```

**Frontend folder structure:**
```
frontend/
├── src/
│   ├── App.jsx
│   ├── components/
│   │   ├── CameraPanel.jsx       # RGB + Depth stream
│   │   ├── MapPanel.jsx          # Occupancy map + robot pose
│   │   ├── LidarOverlay.jsx      # Scan points on canvas
│   │   ├── TelemetryPanel.jsx    # Motor V/I/T graphs
│   │   ├── ControlPanel.jsx      # Joystick + buttons
│   │   └── StatusBar.jsx         # Node health indicators
│   ├── store/
│   │   └── robotStore.js         # Zustand global state
│   ├── hooks/
│   │   ├── useWebSocket.js       # Reusable WS hook
│   │   └── useRobotState.js      # Robot state aggregator
│   └── utils/
│       ├── mapUtils.js           # OccupancyGrid → canvas
│       └── scanUtils.js          # LaserScan → canvas points
```

---

### ✅ Phase 2 — Backend: ROS2 Bridge (Day 3–5)

#### `ros_node.py` — Core ROS2 subscriber node

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Image
from std_msgs.msg import Float32MultiArray, Bool
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import threading, asyncio

class RobotBridgeNode(Node):
    def __init__(self, data_store):
        super().__init__('dashboard_bridge')
        self.data = data_store  # shared dict

        # Subscribers
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Float32MultiArray, '/telemetry', self.telemetry_cb, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 1)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.explore_pub = self.create_publisher(Bool, 'explore/resume', 10)

    def scan_cb(self, msg):
        self.data['scan'] = {
            'ranges': list(msg.ranges),
            'angle_min': msg.angle_min,
            'angle_max': msg.angle_max,
            'angle_increment': msg.angle_increment,
        }

    def telemetry_cb(self, msg):
        d = msg.data
        self.data['telemetry'] = {
            'left':  {'voltage': d[0], 'current': d[1], 'temp': d[2]},
            'right': {'voltage': d[3], 'current': d[4], 'temp': d[5]},
        }

    def map_cb(self, msg):
        self.data['map'] = {
            'width': msg.info.width,
            'height': msg.info.height,
            'resolution': msg.info.resolution,
            'origin': {
                'x': msg.info.origin.position.x,
                'y': msg.info.origin.position.y,
            },
            'data': list(msg.data),  # -1=unknown, 0=free, 100=occupied
        }

    def odom_cb(self, msg):
        self.data['odom'] = {
            'x': msg.pose.pose.position.x,
            'y': msg.pose.pose.position.y,
            'yaw': ...,  # extract from quaternion
        }

    def publish_cmd_vel(self, linear_x, angular_z):
        msg = Twist()
        msg.linear.x = linear_x
        msg.angular.z = angular_z
        self.cmd_vel_pub.publish(msg)

    def publish_explore_resume(self, value: bool):
        msg = Bool()
        msg.data = value
        self.explore_pub.publish(msg)
```

#### `main.py` — FastAPI app

```python
import asyncio, threading
import rclpy
from fastapi import FastAPI, WebSocket
from fastapi.middleware.cors import CORSMiddleware
from ros_node import RobotBridgeNode

app = FastAPI()
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"])

data_store = {}  # shared in-memory store

# Start ROS2 in a background thread
def ros_spin():
    rclpy.init()
    node = RobotBridgeNode(data_store)
    app.state.ros_node = node
    rclpy.spin(node)

threading.Thread(target=ros_spin, daemon=True).start()

# WebSocket: push live telemetry + scan every 100ms
@app.websocket("/ws/robot")
async def ws_robot(ws: WebSocket):
    await ws.accept()
    while True:
        await ws.send_json({
            'telemetry': data_store.get('telemetry'),
            'scan': data_store.get('scan'),
            'odom': data_store.get('odom'),
        })
        await asyncio.sleep(0.1)

# REST: publish velocity
@app.post("/api/cmd_vel")
async def cmd_vel(linear_x: float, angular_z: float):
    app.state.ros_node.publish_cmd_vel(linear_x, angular_z)
    return {"status": "ok"}

# REST: exploration toggle
@app.post("/api/explore")
async def explore(resume: bool):
    app.state.ros_node.publish_explore_resume(resume)
    return {"status": "ok"}

# REST: get map snapshot
@app.get("/api/map")
async def get_map():
    return data_store.get('map', {})
```

---

### ✅ Phase 3 — Backend: Camera Streaming (Day 5–6)

The camera must stream MJPEG over HTTP for low latency:

```python
# routers/camera.py
import cv2, numpy as np
from fastapi import APIRouter
from fastapi.responses import StreamingResponse
import rclpy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

router = APIRouter()
bridge = CvBridge()
latest_frame = None  # updated by ROS subscriber

def frame_generator():
    while True:
        if latest_frame is not None:
            _, jpeg = cv2.imencode('.jpg', latest_frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + jpeg.tobytes() + b'\r\n')

@router.get("/stream/color")
def color_stream():
    return StreamingResponse(
        frame_generator(),
        media_type="multipart/x-mixed-replace; boundary=frame"
    )
```

In the frontend, this streams directly in an `<img>` tag:
```jsx
<img src="http://localhost:8000/stream/color" alt="Camera Feed" />
```

---

### ✅ Phase 4 — Frontend Components (Day 7–12)

#### 4a. Camera Panel (`CameraPanel.jsx`)
- Two `<img>` tags: colour stream + depth stream (side by side)
- Toggle button: show/hide depth
- FPS counter overlay

#### 4b. Map Panel (`MapPanel.jsx`)
```jsx
// OccupancyGrid rendering strategy:
// 1. Fetch /api/map → flat array of [-1, 0, 100] values
// 2. Draw onto offscreen <canvas> (width × height pixels)
//    -1 → gray, 0 → white, 100 → black
// 3. Display canvas as map background
// 4. Overlay robot pose marker (circle + heading arrow)
// 5. Overlay LiDAR scan points from WebSocket
// 6. Click-to-navigate: POST to /api/navigate_to_pose
```

Key challenge: Map data arrives as a 1D array. Convert:
```js
// mapUtils.js
export function drawOccupancyGrid(canvas, mapData) {
  const ctx = canvas.getContext('2d');
  const { width, height, data } = mapData;
  const imageData = ctx.createImageData(width, height);
  data.forEach((cell, i) => {
    const color = cell === -1 ? 128 : cell === 0 ? 255 : 0;
    imageData.data[i * 4 + 0] = color;  // R
    imageData.data[i * 4 + 1] = color;  // G
    imageData.data[i * 4 + 2] = color;  // B
    imageData.data[i * 4 + 3] = 255;    // A
  });
  ctx.putImageData(imageData, 0, 0);
}
```

#### 4c. LiDAR Overlay (`LidarOverlay.jsx`)
```jsx
// Convert polar scan → Cartesian points
// Draw on canvas at robot-centric coordinates
export function scanToPoints(scan) {
  return scan.ranges.map((r, i) => {
    const angle = scan.angle_min + i * scan.angle_increment;
    return { x: r * Math.cos(angle), y: r * Math.sin(angle) };
  }).filter(p => isFinite(p.x));
}
```

#### 4d. Telemetry Panel (`TelemetryPanel.jsx`)
- Two cards: Left Motor / Right Motor
- Each card: Voltage gauge, Current bar, Temperature indicator
- Time-series line charts (last 60 seconds) using Recharts
- Color-coded alerts: yellow if temp > 50°C, red if > 70°C

```jsx
<LineChart data={telemetryHistory} width={400} height={200}>
  <Line dataKey="left.temp" stroke="#ff7300" name="Left Temp" />
  <Line dataKey="right.temp" stroke="#387908" name="Right Temp" />
  <YAxis domain={[0, 80]} />
  <Tooltip />
</LineChart>
```

#### 4e. Control Panel (`ControlPanel.jsx`)
```
┌────────────────────────────────────────────┐
│  🕹️ Manual Control                         │
│  ┌──────────────┐   ┌────────────────────┐ │
│  │   Joystick   │   │  Speed: [slider]   │ │
│  │  (nipplejs)  │   │  Max: 1.5 m/s      │ │
│  └──────────────┘   └────────────────────┘ │
│                                            │
│  🔍 Exploration                            │
│  [▶ Start Explore] [⏸ Pause] [⏹ Stop]    │
│                                            │
│  🗺️ Navigation                             │
│  [Set Goal on Map] [Cancel Goal]           │
│                                            │
│  🔧 Motor Control                          │
│  [E-Stop 🚨] ← Big red emergency stop     │
└────────────────────────────────────────────┘
```

Joystick → `/api/cmd_vel`:
```js
// nipplejs callback → send cmd_vel
joystick.on('move', (_, data) => {
  const linearX = (data.vector.y * maxSpeed).toFixed(2);
  const angularZ = (-data.vector.x * maxTurn).toFixed(2);
  fetch('/api/cmd_vel', {
    method: 'POST',
    body: JSON.stringify({ linear_x: linearX, angular_z: angularZ })
  });
});
joystick.on('end', () => {
  fetch('/api/cmd_vel', { method: 'POST',
    body: JSON.stringify({ linear_x: 0, angular_z: 0 }) });
});
```

#### 4f. Status Bar (`StatusBar.jsx`)
- Heartbeat indicator for each ROS node (green/red dot)
- ROS2 connection status
- Exploration state: IDLE / EXPLORING / RETURNING / COMPLETE
- Last seen timestamp per topic

---

### ✅ Phase 5 — WebSocket Integration (Day 10–11)

```js
// hooks/useWebSocket.js
import { useEffect, useRef } from 'react';
import { useRobotStore } from '../store/robotStore';

export function useRobotWebSocket() {
  const ws = useRef(null);
  const { setTelemetry, setScan, setOdom } = useRobotStore();

  useEffect(() => {
    ws.current = new WebSocket('ws://localhost:8000/ws/robot');
    ws.current.onmessage = (event) => {
      const data = JSON.parse(event.data);
      if (data.telemetry) setTelemetry(data.telemetry);
      if (data.scan)      setScan(data.scan);
      if (data.odom)      setOdom(data.odom);
    };
    return () => ws.current?.close();
  }, []);
}
```

```js
// store/robotStore.js
import { create } from 'zustand';

export const useRobotStore = create((set) => ({
  telemetry: null,
  scan: null,
  odom: null,
  map: null,
  explorationState: 'idle',

  setTelemetry: (telemetry) => set({ telemetry }),
  setScan: (scan) => set({ scan }),
  setOdom: (odom) => set({ odom }),
  setMap: (map) => set({ map }),
  setExplorationState: (s) => set({ explorationState: s }),
}));
```

---

### ✅ Phase 6 — Navigate-to-Pose from UI (Day 12–13)

Allow the user to click on the map to send a navigation goal:

**Backend (`routers/control.py`):**
```python
from rclpy_action import ActionClient
from nav2_msgs.action import NavigateToPose

@router.post("/api/navigate_to_pose")
async def navigate(x: float, y: float, theta: float = 0.0):
    # Send NavigateToPose action goal via rclpy
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    # ... set orientation from theta
    app.state.ros_node.nav_client.send_goal_async(goal)
    return {"status": "goal sent"}
```

**Frontend click handler:**
```js
// MapPanel.jsx
const handleMapClick = (event) => {
  const { worldX, worldY } = screenToWorld(event, mapInfo);
  fetch('/api/navigate_to_pose', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ x: worldX, y: worldY })
  });
};
```

---

### ✅ Phase 7 — UI Layout & Dashboard Design (Day 13–14)

**Suggested dashboard grid layout:**

```
┌─────────────────────────────────────────────────────────┐
│  🤖 Robot Dashboard          [●CONNECTED] [E-STOP 🚨]  │
├──────────────────────┬──────────────────────────────────┤
│                      │                                  │
│   📷 Camera Feed     │   🗺️ Map + LiDAR View            │
│   (Color Stream)     │   (occupancy grid +              │
│                      │    scan overlay +                │
│   📷 Depth Feed      │    robot pose marker)            │
│   (Depth Stream)     │                                  │
├──────────────────────┴──────────────────────────────────┤
│  ⚡ Motor Telemetry             🕹️ Controls              │
│  Left:  V=12.1V  I=1.2A  T=38°C   [Joystick]           │
│  Right: V=12.0V  I=1.1A  T=37°C   [Explore ▶⏸⏹]       │
│  [Voltage Graph] [Temp Graph]     [Set Nav Goal]        │
└─────────────────────────────────────────────────────────┘
```

**Dark theme palette:**
- Background: `#0f172a` (slate-900)
- Card: `#1e293b` (slate-800)
- Accent: `#3b82f6` (blue-500)
- Success: `#22c55e` (green-500)
- Danger: `#ef4444` (red-500)
- Text: `#f1f5f9` (slate-100)

---

## 🔒 Security & Deployment Considerations

| Concern | Solution |
|---------|---------|
| Unauthenticated control | Add JWT auth (FastAPI-JWT-Auth) for E-Stop and navigation endpoints |
| Camera stream on LAN | Restrict to local network; do not expose publicly |
| Serial port access | Run backend with correct permissions (`dialout` group on Linux) |
| ROS2 node crash | Watchdog: backend health endpoint `/api/health` to check node status |
| CORS | Restrict `allow_origins` to known frontend URL in production |

---

## 📦 Final Project Structure

```
robot-ui/
├── backend/
│   ├── main.py
│   ├── ros_node.py
│   ├── routers/
│   │   ├── camera.py
│   │   ├── control.py
│   │   ├── map.py
│   │   └── telemetry.py
│   ├── models/schemas.py
│   └── requirements.txt
│
└── frontend/
    ├── src/
    │   ├── App.jsx
    │   ├── components/
    │   │   ├── CameraPanel.jsx
    │   │   ├── MapPanel.jsx
    │   │   ├── LidarOverlay.jsx
    │   │   ├── TelemetryPanel.jsx
    │   │   ├── ControlPanel.jsx
    │   │   └── StatusBar.jsx
    │   ├── store/robotStore.js
    │   ├── hooks/
    │   │   ├── useWebSocket.js
    │   │   └── useRobotState.js
    │   └── utils/
    │       ├── mapUtils.js
    │       └── scanUtils.js
    ├── package.json
    └── vite.config.js
```

---

## 🚀 Running the Dashboard

```bash
# Terminal 1: Start ROS2 robot stack
source install/setup.bash
ros2 launch virtual_lab spawn_robot.launch.py

# Terminal 2: Start FastAPI backend
cd backend
uvicorn main:app --reload --host 0.0.0.0 --port 8000

# Terminal 3: Start React frontend
cd frontend
npm run dev
# → Opens at http://localhost:5173
```

---

## 📋 Development Milestones

| Milestone | Target | Description |
|-----------|--------|-------------|
| M1 — Backend ROS Bridge | Day 3 | FastAPI + rclpy node running, `/api/health` works |
| M2 — Camera Stream | Day 5 | MJPEG stream visible in browser |
| M3 — WebSocket Data | Day 7 | Telemetry + scan live in browser console |
| M4 — Map Rendering | Day 9 | OccupancyGrid displayed on canvas |
| M5 — Motor Telemetry UI | Day 10 | Voltage/current/temp cards + graphs |
| M6 — Joystick Control | Day 11 | Robot moves from browser joystick |
| M7 — Exploration Control | Day 12 | Start/stop exploration from UI |
| M8 — Click-to-Navigate | Day 13 | Click map → robot navigates |
| M9 — Polish & Deploy | Day 14 | Dark theme, error handling, production build |

---

## ⚠️ Known Challenges & Solutions

| Challenge | Solution |
|-----------|---------|
| Map data is huge (e.g. 2000×2000 cells) | Use WebSocket only for updates (not full map every frame); cache and redraw only on change |
| Camera latency | Use MJPEG over HTTP (not WebSocket); or WebRTC for sub-100ms |
| rclpy not thread-safe | Run ROS spin in dedicated thread; use `asyncio.Queue` to pass data to FastAPI |
| LiDAR points flicker | Render on canvas with `requestAnimationFrame`, smooth with alpha blending |
| E-Stop reliability | Use REST endpoint (not WebSocket) so it's atomic and acknowledged |
| `/map` topic too slow (SLAM) | Subscribe once, cache, diff-update when map changes |
