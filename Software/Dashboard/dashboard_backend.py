#!/usr/bin/env python3
"""
Autonomous Ground Vehicle (AGV) Central Dashboard Backend Service.
Coordinates:
1. Frontier Autonomous Exploration & SLAM (real_navigation_with_slam.launch.py + real_explore.launch.py)
2. Map Saving & Listing (~/jetbot/maps/)
3. Face Recognition & Management (~/jetbot/Bot/Software/Segmentation_Model/reference_faces/)
4. Autonomous Person Search Pipeline (real_navigation.launch.py + person_finder_node.py + map_search_navigator.py)
5. Holonomic Mecanum Teleop Override (/cmd_vel)
6. Automated Motion Testing (motion_test.py)
7. Dual Stream MJPEG Vision & Depth Server
"""

import argparse
import base64
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid

# Ensure consistent ROS 2 domain and DDS discovery environment
os.environ.setdefault("ROS_DOMAIN_ID", "5")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "0")
from collections import deque
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn

import cv2
import numpy as np
import yaml

# Try importing rclpy for ROS 2 native topics
try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist, PointStamped, TransformStamped
    from std_msgs.msg import Bool
    from nav_msgs.msg import Odometry
    from visualization_msgs.msg import Marker, MarkerArray
    import tf2_ros
    import tf2_geometry_msgs
    HAVE_ROS2 = True
except ImportError:
    HAVE_ROS2 = False
    print("[WARN] rclpy not found in Python path; running with process-level ROS 2 commands.")

# ================================================================
# Path Configurations
# ================================================================
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
WORKSPACE_ROOT = os.path.abspath(os.path.join(BASE_DIR, "..", "..", ".."))  # /home/student/jetbot
MAPS_DIR = os.path.join(WORKSPACE_ROOT, "maps")
SEGMENTATION_DIR = os.path.join(WORKSPACE_ROOT, "Bot", "Software", "Segmentation_Model")
SEGMENTATION_VENV_PYTHON = os.path.join(SEGMENTATION_DIR, ".venv", "bin", "python3")
REFERENCE_FACES_DIR = os.path.join(SEGMENTATION_DIR, "reference_faces")
DATABASE_FILE = os.path.join(REFERENCE_FACES_DIR, "database.json")
ROS_WORKSPACE = os.path.join(WORKSPACE_ROOT, "Bot", "Software", "Ros")
NAV_REAL_YAML = os.path.join(ROS_WORKSPACE, "src", "virtual_lab", "config", "navigation_real.yaml")
MOTION_TEST_SCRIPT = os.path.join(ROS_WORKSPACE, "test_scripts", "motion_test.py")

DEFAULT_HTTP_HOST = "0.0.0.0"
DEFAULT_HTTP_PORT = 5001

MATCH_THRESHOLD = 0.30
PROCESS_EVERY_N_FRAMES = 2
DETECTION_SIZE = (640, 480)

# ================================================================
# Utility Functions
# ================================================================
def normalize_embedding(embedding):
    embedding = np.asarray(embedding, dtype=np.float32)
    norm = np.linalg.norm(embedding)
    if norm == 0:
        return embedding
    return embedding / norm

def get_bash_prefix():
    """Generates source prefix for ROS 2 commands."""
    domain_id = os.environ.get("ROS_DOMAIN_ID", "5")
    localhost_only = os.environ.get("ROS_LOCALHOST_ONLY", "0")
    return (
        f"export ROS_DOMAIN_ID={domain_id}; "
        f"export ROS_LOCALHOST_ONLY={localhost_only}; "
        "source /opt/ros/humble/setup.bash 2>/dev/null || true; "
        f"source {os.path.join(ROS_WORKSPACE, 'install', 'setup.bash')} 2>/dev/null || true; "
    )

# ================================================================
# Face Database Manager
# ================================================================
class FaceDatabase:
    def __init__(self, folder_path=REFERENCE_FACES_DIR, db_file=DATABASE_FILE):
        self.folder_path = folder_path
        self.db_file = db_file
        self.lock = threading.RLock()
        self.persons = []
        os.makedirs(self.folder_path, exist_ok=True)
        self.load()

    def load(self):
        with self.lock:
            if os.path.exists(self.db_file):
                try:
                    with open(self.db_file, "r") as f:
                        self.persons = json.load(f)
                    print(f"[DATABASE] Loaded {len(self.persons)} enrolled persons from database.json")
                    return
                except Exception as e:
                    print(f"[WARN] Could not load database.json: {e}")

            # Re-index existing images in folder if database.json was absent
            self.persons = []
            valid_exts = (".jpg", ".jpeg", ".png", ".webp")
            for fname in os.listdir(self.folder_path):
                if fname.lower().endswith(valid_exts):
                    # extract name
                    base_name = os.path.splitext(fname)[0]
                    clean_name = re.sub(r"_[a-f0-9]{8}$", "", base_name)
                    self.persons.append({
                        "id": str(uuid.uuid4())[:8],
                        "name": clean_name,
                        "image_file": fname,
                        "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                        "embedding": None,
                    })
            if self.persons:
                self.save()

    def save(self):
        with self.lock:
            try:
                with open(self.db_file, "w") as f:
                    json.dump(self.persons, f, indent=2)
            except Exception as e:
                print(f"[ERROR] Failed to save database.json: {e}")

    def add_person(self, name, image_bgr, face_app):
        embedding = None
        if face_app is not None:
            try:
                faces = face_app.get(image_bgr)
                if faces and len(faces) > 0:
                    faces = sorted(
                        faces,
                        key=lambda f: ((f.bbox[2] - f.bbox[0]) * (f.bbox[3] - f.bbox[1])),
                        reverse=True,
                    )
                    face = faces[0]
                    if face.normed_embedding is not None:
                        embedding = normalize_embedding(face.normed_embedding).tolist()
            except Exception as e:
                print(f"[DATABASE] Face analysis warning: {e}")

        person_id = str(uuid.uuid4())[:8]
        safe_name = "".join(c for c in name if c.isalnum() or c in ("-", "_")).strip() or "person"
        filename = f"{safe_name}_{person_id}.jpg"
        filepath = os.path.join(self.folder_path, filename)
        cv2.imwrite(filepath, image_bgr)

        record = {
            "id": person_id,
            "name": name.strip(),
            "image_file": filename,
            "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "embedding": embedding,
        }

        with self.lock:
            self.persons.append(record)
        self.save()
        print(f"[DATABASE] Enrolled '{name}' -> saved to {filename}")
        return True, record

    def delete_person(self, person_id):
        with self.lock:
            found = False
            remaining = []
            for p in self.persons:
                if p["id"] == person_id or p["name"].lower() == person_id.lower():
                    found = True
                    img_path = os.path.join(self.folder_path, p.get("image_file", ""))
                    if os.path.exists(img_path):
                        try:
                            os.remove(img_path)
                        except Exception:
                            pass
                else:
                    remaining.append(p)
            self.persons = remaining
        if found:
            self.save()
        return found

    def get_reference_embeddings(self):
        with self.lock:
            refs = []
            for p in self.persons:
                if p.get("embedding"):
                    emb = np.array(p["embedding"], dtype=np.float32)
                    refs.append((p["name"], normalize_embedding(emb)))
            return refs

    def get_public_list(self):
        with self.lock:
            return [
                {
                    "id": p["id"],
                    "name": p["name"],
                    "image_file": p["image_file"],
                    "created_at": p.get("created_at", ""),
                    "has_embedding": bool(p.get("embedding")),
                }
                for p in self.persons
            ]


# ================================================================
# Face Recognition & Camera Stream Engine
# ================================================================
class VisionStreamEngine:
    def __init__(self, database, ros_bridge=None, proc_ctrl=None):
        self.database = database
        self.ros_bridge = ros_bridge
        self.proc_ctrl = proc_ctrl
        self.face_app = None
        self.model_status = "unloaded"
        self.camera_source = "realsense"
        self.is_camera_running = False
        self.latest_frame = None
        self.latest_depth_frame = None
        self.latest_detections = []
        self.display_fps = 0.0
        self.match_threshold = MATCH_THRESHOLD
        self.process_every_n_frames = PROCESS_EVERY_N_FRAMES
        self.pipeline = None
        self.rs_module = None
        self.cap = None
        self.lock = threading.Lock()
        self.stop_signal = threading.Event()

        # Initialize standby blank frame immediately
        blank = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.putText(blank, "Perception Standby", (180, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2)
        self.latest_frame = blank

        # Background load model and camera so HTTP server is never blocked
        threading.Thread(target=self._load_insightface, daemon=True).start()
        self._start_camera_thread()

    def _load_insightface(self):
        print("[VISION] Initializing InsightFace ArcFace buffalo_l...")
        try:
            from insightface.app import FaceAnalysis
            # Prefer CUDA on Jetson Orin Nano, fallback to CPU
            providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
            app = FaceAnalysis(name="buffalo_l", allowed_modules=["detection", "recognition"], providers=providers)
            app.prepare(ctx_id=0, det_size=DETECTION_SIZE, det_thresh=0.50)
            self.face_app = app
            self.model_status = "loaded"
            print("[VISION] InsightFace model initialized successfully.")
        except Exception as e:
            try:
                from insightface.app import FaceAnalysis
                app = FaceAnalysis(name="buffalo_l", allowed_modules=["detection", "recognition"], providers=["CPUExecutionProvider"])
                app.prepare(ctx_id=-1, det_size=DETECTION_SIZE, det_thresh=0.50)
                self.face_app = app
                self.model_status = "loaded (CPU)"
                print("[VISION] InsightFace loaded with CPUExecutionProvider.")
            except Exception as e2:
                self.model_status = f"error ({e2})"
                print(f"[VISION ERROR] Could not load InsightFace: {e2}")

    def _start_camera_thread(self):
        t = threading.Thread(target=self._capture_and_process_loop, daemon=True)
        t.start()

    def _capture_and_process_loop(self):
        # 1. Try Intel RealSense
        try:
            import pyrealsense2 as rs
            self.rs_module = rs
            pipeline = rs.pipeline()
            config = rs.config()
            config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
            config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            align = rs.align(rs.stream.color)
            colorizer = rs.colorizer()

            pipeline.start(config)
            self.pipeline = pipeline
            self.is_camera_running = True
            print("[VISION] Connected to Intel RealSense D435i hardware pipeline.")

            frame_count = 0
            t_last_fps = time.time()
            fps_count = 0

            while not self.stop_signal.is_set():
                frames = pipeline.wait_for_frames(timeout_ms=5000)
                aligned_frames = align.process(frames)
                color_frame = aligned_frames.get_color_frame()
                depth_frame = aligned_frames.get_depth_frame()

                if not color_frame:
                    continue

                color_image = np.asanyarray(color_frame.get_data())
                depth_colormap = None
                if depth_frame:
                    colorized_depth = colorizer.colorize(depth_frame)
                    depth_colormap = np.asanyarray(colorized_depth.get_data())

                frame_count += 1
                fps_count += 1
                now = time.time()
                if now - t_last_fps >= 1.0:
                    self.display_fps = fps_count / (now - t_last_fps)
                    fps_count = 0
                    t_last_fps = now

                # Run inference periodically
                annotated = color_image.copy()
                if frame_count % self.process_every_n_frames == 0:
                    detections = self._run_face_inference(color_image, depth_frame)
                    with self.lock:
                        self.latest_detections = detections

                    if detections and self.ros_bridge:
                        for d in detections:
                            if d.get("matched") and d.get("position_3d"):
                                self.ros_bridge.publish_person_tf(d["name"], d["confidence"], d["position_3d"])
                                if self.proc_ctrl:
                                    self.proc_ctrl.target_spotted = True
                                    self.proc_ctrl.target_info = f"Found {d['name']} ({d['confidence']:.2f})"

                # Draw annotations
                with self.lock:
                    dets = list(self.latest_detections)

                for d in dets:
                    x1, y1, x2, y2 = d["bbox"]
                    color = (0, 255, 0) if d["matched"] else (0, 0, 255)
                    cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 2)
                    label = f"{d['name']} ({d['confidence']:.2f})"
                    if d.get("position_3d"):
                        p = d["position_3d"]
                        label += f" | {p['x']:.2f}m, {p['z']:.2f}m"
                    cv2.putText(annotated, label, (x1, max(18, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

                with self.lock:
                    self.latest_frame = annotated
                    self.latest_depth_frame = depth_colormap

            pipeline.stop()
            return
        except Exception as e:
            print(f"[VISION] RealSense hardware not directly accessible ({e}). Attempting OpenCV/V4L fallback...")

        # 2. OpenCV Camera Fallback
        cap = cv2.VideoCapture(0)
        self.cap = cap
        if cap.isOpened():
            self.is_camera_running = True
            print("[VISION] Opened default VideoCapture(0).")
            while not self.stop_signal.is_set():
                ret, frame = cap.read()
                if not ret:
                    time.sleep(0.05)
                    continue
                annotated = frame.copy()
                with self.lock:
                    self.latest_frame = annotated
                time.sleep(0.03)
            cap.release()
            return

        # 3. Synthetic frame generator fallback
        print("[VISION] Using synthetic perception test stream.")
        self.is_camera_running = True
        while not self.stop_signal.is_set():
            synth = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.putText(synth, "Hardware Camera Stream Active", (80, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 120), 2)
            cv2.putText(synth, time.strftime("%Y-%m-%d %H:%M:%S"), (150, 250), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
            with self.lock:
                self.latest_frame = synth
            time.sleep(0.05)

    def _run_face_inference(self, image_bgr, depth_frame):
        if self.face_app is None:
            return []
        try:
            faces = self.face_app.get(image_bgr)
        except Exception:
            return []

        references = self.database.get_reference_embeddings()
        results = []

        for f in faces:
            bbox = [int(v) for v in f.bbox]
            best_name = "Unknown"
            best_sim = 0.0
            matched = False

            if f.normed_embedding is not None and references:
                emb = normalize_embedding(f.normed_embedding)
                for ref_name, ref_emb in references:
                    sim = float(np.dot(emb, ref_emb))
                    if sim > best_sim:
                        best_sim = sim
                        best_name = ref_name

                if best_sim >= self.match_threshold:
                    matched = True

            pos_3d = None
            if depth_frame and self.rs_module:
                cx = (bbox[0] + bbox[2]) // 2
                cy = (bbox[1] + bbox[3]) // 2
                try:
                    depth_m = depth_frame.get_distance(cx, cy)
                    if depth_m > 0:
                        intr = depth_frame.get_profile().as_video_stream_profile().intrinsics
                        pt = self.rs_module.rs2_deproject_pixel_to_point(intr, [cx, cy], depth_m)
                        pos_3d = {"x": float(pt[0]), "y": float(pt[1]), "z": float(pt[2])}
                except Exception:
                    pass

            results.append({
                "name": best_name if matched else "Unknown",
                "confidence": best_sim,
                "matched": matched,
                "bbox": bbox,
                "position_3d": pos_3d,
            })
        return results


# ================================================================
# Process & Application Controller
# ================================================================
class ProcessController:
    """Manages launch files and nodes for both applications and motion test."""
    def __init__(self, ros_bridge=None):
        self.processes = {}  # key -> list of subprocess.Popen
        self.logs = {}       # key -> deque
        self.lock = threading.Lock()
        self.ros_bridge = ros_bridge
        self.target_spotted = False
        self.target_info = None
        self.auto_return_home_exploration = True
        self.explore_returning_home = False
        self.explore_finish_handled = False
        self.person_navigator_proc = None
        self.return_home_proc = None

    def _log(self, app_key, message):
        with self.lock:
            if app_key not in self.logs:
                self.logs[app_key] = deque(maxlen=250)
            entry = f"[{time.strftime('%H:%M:%S')}] {message}"
            self.logs[app_key].append(entry)
            print(f"[{app_key.upper()}] {message}")

    def get_logs(self, app_key):
        with self.lock:
            return list(self.logs.get(app_key, []))

    def is_running(self, app_key):
        with self.lock:
            procs = self.processes.get(app_key, [])
            if not procs:
                return False
            # Check if any process in the group is still alive
            alive = False
            for p in procs:
                if p.poll() is None:
                    alive = True
            return alive

    def _spawn_process(self, app_key, cmd_str):
        self._log(app_key, f"Executing: {cmd_str}")
        full_cmd = get_bash_prefix() + cmd_str
        proc = subprocess.Popen(
            full_cmd,
            shell=True,
            executable="/bin/bash",
            preexec_fn=os.setsid,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )

        with self.lock:
            if app_key not in self.processes:
                self.processes[app_key] = []
            self.processes[app_key].append(proc)

        def stream_reader(p, k):
            try:
                for line in iter(p.stdout.readline, ''):
                    clean_line = line.strip()
                    if clean_line:
                        self._log(k, clean_line)
                        if "TARGET DETECTED" in clean_line or "TARGET LOCATED" in clean_line:
                            self.target_spotted = True
                            self.target_info = clean_line
                        if k == "exploration":
                            if "Returning to initial pose" in clean_line:
                                self.explore_returning_home = True
                            elif (
                                "No frontiers found, stopping" in clean_line
                                or "All frontiers traversed/tried out, stopping" in clean_line
                            ):
                                self._handle_exploration_finished()
            except Exception:
                pass
            finally:
                p.stdout.close()

        t = threading.Thread(target=stream_reader, args=(proc, app_key), daemon=True)
        t.start()
        return proc

    def stop_app(self, app_key):
        with self.lock:
            procs = self.processes.get(app_key, [])
            if not procs:
                return False

        self._log(app_key, f"Sending termination signal to {app_key}...")
        for p in procs:
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
                except Exception:
                    pass

        # Give 2.5 seconds for clean ROS 2 shutdown
        time.sleep(1.5)
        for p in procs:
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGTERM)
                except Exception:
                    pass

        with self.lock:
            self.processes[app_key] = []
        self._log(app_key, "Stopped.")
        return True

    def reset_target(self):
        with self.lock:
            self.target_spotted = False
            self.target_info = None
        self._log("person_finder", "Person search state reset by user.")
        return True

    # ── Application 0: Robot Bringup & ROS Bridge ──
    def start_bringup(self):
        if self.is_running("bringup"):
            return False, "Hardware bringup is already running."

        self.stop_app("bringup")
        self._log("bringup", "Launching Hardware Bringup (mecanum driver, IMU, LiDAR, EKF, TFs)...")
        self._spawn_process(
            "bringup",
            "ros2 launch robot_bringup bringup.launch.py"
        )
        time.sleep(2.0)
        self._log("bringup", "Launching ROS Bridge WebSocket Server (port 9090)...")
        self._spawn_process(
            "bringup",
            "ros2 launch rosbridge_server rosbridge_websocket_launch.xml"
        )
        return True, "Hardware bringup and ROS Bridge launched."

    # ── Application 1: Frontier Exploration & SLAM ──
    def _handle_exploration_finished(self):
        with self.lock:
            if self.explore_finish_handled:
                return
            self.explore_finish_handled = True
            should_auto_return = self.auto_return_home_exploration

        if not should_auto_return:
            return

        def delayed_check():
            time.sleep(2.5)
            if not self.is_running("exploration"):
                return
            if self.explore_returning_home:
                self._log("exploration", "[NAV2] Frontier exploration finished; explore node is returning to initial pose.")
                return
            self._log("exploration", "[NAV2] Frontier exploration finished; sending Return-to-Home goal...")
            self.return_to_home(app_key="exploration", pause_explore=False)

        threading.Thread(target=delayed_check, daemon=True).start()

    def start_exploration(self, return_home=True):
        if self.is_running("exploration"):
            return False, "Exploration is already running."

        self.stop_app("exploration")
        self.auto_return_home_exploration = bool(return_home)
        self.explore_returning_home = False
        self.explore_finish_handled = False
        if self.ros_bridge:
            self.ros_bridge.reset_home_pose()

        self._log("exploration", "Starting SLAM Toolbox & Nav2 stack...")
        self._spawn_process(
            "exploration",
            "ros2 launch virtual_lab real_navigation_with_slam.launch.py"
        )

        if self.ros_bridge:
            self.ros_bridge.schedule_record_home_pose(max_wait_sec=15.0)

        time.sleep(3.0)
        self._log("exploration", "Starting Frontier Exploration node...")
        self._spawn_process(
            "exploration",
            "ros2 launch explore real_explore.launch.py"
        )
        return True, "Exploration launched."

    def pause_resume_exploration(self, resume=True):
        val_str = "true" if resume else "false"
        cmd = f"ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{{data: {val_str}}}'"
        subprocess.Popen(get_bash_prefix() + cmd, shell=True, executable="/bin/bash")
        state = "Resumed" if resume else "Paused"
        self._log("exploration", f"Exploration state set to: {state}")
        return True, f"Exploration {state}."

    # ── Map Saver ──
    def save_map(self, map_name):
        safe_name = re.sub(r"[^a-zA-Z0-9_\-]", "", map_name.strip())
        if not safe_name:
            return False, "Invalid map name."

        map_path = os.path.join(MAPS_DIR, safe_name)
        self._log("exploration", f"Saving map to: {map_path} (.yaml and .pgm)...")
        cmd = f"ros2 run nav2_map_server map_saver_cli -f {map_path}"
        res = subprocess.run(
            get_bash_prefix() + cmd,
            shell=True,
            executable="/bin/bash",
            capture_output=True,
            text=True,
            timeout=15,
        )

        yaml_file = map_path + ".yaml"
        if os.path.exists(yaml_file):
            self._log("exploration", f"Map saved successfully: {yaml_file}")
            return True, f"Map successfully saved as {safe_name}.yaml"
        else:
            err = res.stderr or res.stdout or "Map server timed out."
            self._log("exploration", f"Failed to save map: {err}")
            return False, f"Failed to save map: {err}"

    # ── Application 2: Autonomous Person Finding ──
    def start_person_finder(self, map_name="my_new_map.yaml", spacing=0.5, min_wall_dist=0.3,
                            spin_at_start=True, start_spin_dist=3.14, spin_corners_only=True,
                            return_home=True):
        if self.is_running("person_finder"):
            return False, "Person finder application is already running."

        self.target_spotted = False
        self.target_info = None
        self.stop_app("person_finder")
        if self.ros_bridge:
            self.ros_bridge.reset_home_pose()

        map_full_path = os.path.join(MAPS_DIR, map_name)
        if not os.path.exists(map_full_path):
            return False, f"Map file not found: {map_full_path}"

        python_bin = SEGMENTATION_VENV_PYTHON if os.path.exists(SEGMENTATION_VENV_PYTHON) else "python3"
        finder_script = os.path.join(SEGMENTATION_DIR, "person_finder_node.py")
        navigator_script = os.path.join(SEGMENTATION_DIR, "map_search_navigator.py")

        # Step 1: Nav2 with static map
        self._log("person_finder", f"Launching Nav2 localization & navigation on map: {map_name}...")
        self._spawn_process(
            "person_finder",
            f"ros2 launch virtual_lab real_navigation.launch.py map:={map_full_path}"
        )

        if self.ros_bridge:
            self.ros_bridge.schedule_record_home_pose(max_wait_sec=15.0)

        time.sleep(3.5)  # Allow Nav2 costmaps and map server to fully activate

        # Step 2: Autonomous Search Navigator (perception & TFs handled live by VisionStreamEngine)
        start_spin_flag = "--spin-at-start" if spin_at_start else "--no-spin-at-start"
        corner_flag = "--spin-corners-only" if spin_corners_only else "--spin-all-posts"
        home_flag = "--return-home" if return_home else "--no-return-home"
        nav_cmd = (
            f"{python_bin} {navigator_script} "
            f"--spacing {spacing} --min-wall-dist {min_wall_dist} "
            f"{start_spin_flag} --start-spin-dist {start_spin_dist} {corner_flag} {home_flag}"
        )
        self._log("person_finder", f"Launching Map Coverage Navigator: {nav_cmd}")
        self.person_navigator_proc = self._spawn_process("person_finder", nav_cmd)

        return True, "Autonomous person finding mission launched."

    def return_to_home(self, app_key=None, pause_explore=True):
        """Pause/stop active autonomous goal and send Nav2 NavigateToPose back to recorded home pose."""
        explore_active = self.is_running("exploration")
        finder_active = self.is_running("person_finder")
        if not explore_active and not finder_active:
            return False, "No active Nav2 stack found. Start SLAM & Exploration or Person Finder first."

        log_key = app_key if app_key in ("exploration", "person_finder") else (
            "exploration" if explore_active else "person_finder"
        )

        if pause_explore and explore_active:
            self.pause_resume_exploration(False)
            time.sleep(0.4)

        if finder_active and self.person_navigator_proc and self.person_navigator_proc.poll() is None:
            self._log("person_finder", "[NAV2] Stopping search patrol script to return home...")
            try:
                os.killpg(os.getpgid(self.person_navigator_proc.pid), signal.SIGINT)
                time.sleep(0.6)
            except Exception:
                pass

        if self.return_home_proc and self.return_home_proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.return_home_proc.pid), signal.SIGINT)
            except Exception:
                pass

        hp = self.ros_bridge.get_home_pose() if self.ros_bridge else {"x": 0.0, "y": 0.0, "qz": 0.0, "qw": 1.0}
        x = round(float(hp["x"]), 4)
        y = round(float(hp["y"]), 4)
        qz = round(float(hp["qz"]), 6)
        qw = round(float(hp["qw"]), 6)

        goal_yaml = (
            f"{{pose: {{header: {{frame_id: 'map'}}, "
            f"pose: {{position: {{x: {x}, y: {y}, z: 0.0}}, "
            f"orientation: {{x: 0.0, y: 0.0, z: {qz}, w: {qw}}}}}}}}}"
        )
        cmd = f"ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \"{goal_yaml}\""
        self._log(log_key, f"[NAV2] Returning to Home pose (X={x:+.2f}m, Y={y:+.2f}m)...")
        self.return_home_proc = self._spawn_process(log_key, cmd)
        return True, f"Returning to home pose (X={x:+.2f}m, Y={y:+.2f}m)."

    # ── Application 4: Motion Test ──
    def start_motion_test(self, test_type="forward", value=0.5):
        if self.is_running("motion_test"):
            return False, "A motion test is already running."

        self.stop_app("motion_test")
        flag_map = {
            "forward": f"--forward {value}",
            "backward": f"--backward {value}",
            "strafe": f"--strafe {value}",
            "rotate": f"--rotate {value}",
            "square": f"--square {value}",
        }
        arg_str = flag_map.get(test_type, f"--forward {value}")
        cmd = f"python3 {MOTION_TEST_SCRIPT} {arg_str}"
        self._log("motion_test", f"Starting automated test: {cmd}")
        self._spawn_process("motion_test", cmd)
        return True, f"Motion test ({test_type}) started."


# ================================================================
# ROS 2 Native Node for Teleop & Odometry (if rclpy available)
# ================================================================
class DashboardRosNode:
    def __init__(self):
        self.node = None
        self.cmd_pub = None
        self.target_found_pub = None
        self.marker_pub = None
        self.tf_buffer = None
        self.tf_listener = None
        self.tf_broadcaster = None
        self.static_tf_broadcaster = None
        self.latest_odom = {"x": 0.0, "y": 0.0, "yaw": 0.0, "linear": 0.0, "angular": 0.0}
        self.home_pose = {"x": 0.0, "y": 0.0, "qz": 0.0, "qw": 1.0, "recorded": False}
        self.lock = threading.Lock()
        self.last_tf_pub_t = 0.0

        if HAVE_ROS2:
            try:
                rclpy.init(args=None)
                self.node = Node("agv_dashboard_backend")
                self.cmd_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
                self.target_found_pub = self.node.create_publisher(Bool, "/camera/face_recognition/target_found", 10)
                self.marker_pub = self.node.create_publisher(MarkerArray, "camera/face_recognition/person_markers", 10)
                self.tf_buffer = tf2_ros.Buffer()
                self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)
                self.tf_broadcaster = tf2_ros.TransformBroadcaster(self.node)
                self.static_tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self.node)
                self.node.create_subscription(Odometry, "/odom", self._odom_cb, 10)
                threading.Thread(target=self._spin, daemon=True).start()
                print("[ROS 2] Backend native ROS 2 node initialized with TF & Target publishers.")
            except Exception as e:
                print(f"[ROS 2] rclpy init notice: {e}")

    def _spin(self):
        while rclpy.ok():
            try:
                rclpy.spin_once(self.node, timeout_sec=0.1)
            except Exception:
                break

    def reset_home_pose(self):
        with self.lock:
            self.home_pose = {"x": 0.0, "y": 0.0, "qz": 0.0, "qw": 1.0, "recorded": False}

    def record_home_pose(self):
        """Capture current map -> base_link pose as the mission's home pose."""
        if not HAVE_ROS2 or self.tf_buffer is None:
            return False
        try:
            tf = self.tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2),
            )
            with self.lock:
                self.home_pose = {
                    "x": float(tf.transform.translation.x),
                    "y": float(tf.transform.translation.y),
                    "qz": float(tf.transform.rotation.z),
                    "qw": float(tf.transform.rotation.w),
                    "recorded": True,
                }
            return True
        except Exception:
            return False

    def schedule_record_home_pose(self, max_wait_sec=15.0):
        """Wait in background until map -> base_link TF is available, then record home pose."""
        def _wait_and_record():
            deadline = time.perf_counter() + max_wait_sec
            while time.perf_counter() < deadline:
                if self.record_home_pose():
                    return
                time.sleep(0.5)

        threading.Thread(target=_wait_and_record, daemon=True).start()

    def get_home_pose(self):
        with self.lock:
            return dict(self.home_pose)

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))
        with self.lock:
            self.latest_odom = {
                "x": round(float(p.x), 2),
                "y": round(float(p.y), 2),
                "yaw": round(float(yaw_deg), 1),
                "linear": round(float(msg.twist.twist.linear.x), 2),
                "angular": round(float(msg.twist.twist.angular.z), 2),
            }

    def publish_person_tf(self, name, confidence, pos_3d, camera_frame="camera_color_optical_frame", target_frame="map"):
        """Broadcasts dynamic & latched static TF and signals target_found to map_search_navigator."""
        if not HAVE_ROS2 or self.node is None or self.tf_buffer is None:
            return

        now_t = time.perf_counter()
        if now_t - self.last_tf_pub_t < 0.2:  # Throttle to max 5 Hz
            return
        self.last_tf_pub_t = now_t

        pt_cam = PointStamped()
        pt_cam.header.stamp = rclpy.time.Time().to_msg()
        pt_cam.header.frame_id = camera_frame
        pt_cam.point.x = float(pos_3d["x"])
        pt_cam.point.y = float(pos_3d["y"])
        pt_cam.point.z = float(pos_3d["z"])

        timeout = rclpy.duration.Duration(seconds=0.08)
        pt_target = None
        resolved_frame = None

        for frame in (target_frame, "odom", "base_link"):
            try:
                if self.tf_buffer.can_transform(frame, camera_frame, rclpy.time.Time(), timeout=timeout):
                    pt_target = self.tf_buffer.transform(pt_cam, frame, timeout=timeout)
                    resolved_frame = frame
                    break
            except Exception:
                continue

        if pt_target is None:
            return

        stamp = self.node.get_clock().now().to_msg()
        clean_name = name.lower().replace(" ", "_")

        # 1. Dynamic TF: map -> person_<name>
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = resolved_frame
        t.child_frame_id = f"person_{clean_name}"
        t.transform.translation.x = float(pt_target.point.x)
        t.transform.translation.y = float(pt_target.point.y)
        t.transform.translation.z = float(pt_target.point.z)
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

        # 2. Permanent Latched Static TF: map -> target_<name>_final
        static_t = TransformStamped()
        static_t.header.stamp = stamp
        static_t.header.frame_id = resolved_frame
        static_t.child_frame_id = f"target_{clean_name}_final"
        static_t.transform.translation.x = float(pt_target.point.x)
        static_t.transform.translation.y = float(pt_target.point.y)
        static_t.transform.translation.z = float(pt_target.point.z)
        static_t.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(static_t)

        # 3. Publish /camera/face_recognition/target_found (triggers return to home in map_search_navigator!)
        self.target_found_pub.publish(Bool(data=True))

        # 4. RViz 3D Markers
        ma = MarkerArray()
        cyl = Marker()
        cyl.header.frame_id = resolved_frame
        cyl.header.stamp = stamp
        cyl.ns = "target_person"
        cyl.id = 0
        cyl.type = Marker.CYLINDER
        cyl.action = Marker.ADD
        cyl.pose.position.x = float(pt_target.point.x)
        cyl.pose.position.y = float(pt_target.point.y)
        cyl.pose.position.z = max(0.4, float(pt_target.point.z) / 2.0)
        cyl.pose.orientation.w = 1.0
        cyl.scale.x = 0.35
        cyl.scale.y = 0.35
        cyl.scale.z = 1.2
        cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = 0.0, 1.0, 0.0, 0.90
        cyl.lifetime = rclpy.duration.Duration(seconds=0).to_msg()
        ma.markers.append(cyl)

        txt = Marker()
        txt.header.frame_id = resolved_frame
        txt.header.stamp = stamp
        txt.ns = "target_person_label"
        txt.id = 1
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = float(pt_target.point.x)
        txt.pose.position.y = float(pt_target.point.y)
        txt.pose.position.z = float(pt_target.point.z) + 0.35
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.25
        txt.text = f"[TARGET LOCKED] {name} ({confidence:.2f})"
        txt.color.r, txt.color.g, txt.color.b, txt.color.a = 0.1, 1.0, 0.1, 1.0
        txt.lifetime = rclpy.duration.Duration(seconds=0).to_msg()
        ma.markers.append(txt)

        self.marker_pub.publish(ma)
        print(f"[PERCEPTION TF] Published '{static_t.child_frame_id}' on {resolved_frame} (X={pt_target.point.x:+.2f}m, Y={pt_target.point.y:+.2f}m) + target_found")

    def clear_person_markers(self):
        """Clears 3D RViz markers and unlatches target_found state."""
        if not HAVE_ROS2 or self.node is None:
            return
        if self.marker_pub:
            ma = MarkerArray()
            m = Marker()
            m.action = Marker.DELETEALL
            ma.markers.append(m)
            self.marker_pub.publish(ma)
        if self.target_found_pub:
            self.target_found_pub.publish(Bool(data=False))
        self.last_tf_pub_t = 0.0
        print("[ROS 2] Cleared person markers and reset target_found to False.")

    def publish_cmd_vel(self, vx, vy, wz):
        if self.cmd_pub:
            msg = Twist()
            msg.linear.x = float(vx)
            msg.linear.y = float(vy)   # Mecanum strafe!
            msg.angular.z = float(wz)
            self.cmd_pub.publish(msg)
        else:
            # Subprocess fallback
            cmd = (
                f"ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "
                f"'{{linear: {{x: {vx}, y: {vy}, z: 0.0}}, angular: {{x: 0.0, y: 0.0, z: {wz}}}}}'"
            )
            subprocess.Popen(get_bash_prefix() + cmd, shell=True, executable="/bin/bash")


# ================================================================
# Navigation Parameters Manager (navigation_real.yaml)
# ================================================================
NAV_PARAMS_LOCK = threading.Lock()


def _parse_footprint_points(footprint_val):
    """Parse a Nav2 footprint string or list into [[x, y], ...] floats."""
    if isinstance(footprint_val, str):
        pts = json.loads(footprint_val)
    elif isinstance(footprint_val, list):
        pts = footprint_val
    else:
        raise ValueError("Footprint must be a JSON polygon string like '[[0.12, 0.125], ...]'")

    if not isinstance(pts, list) or len(pts) < 3:
        raise ValueError("Footprint polygon must have at least 3 [x, y] vertices.")

    cleaned = []
    for pt in pts:
        if not isinstance(pt, (list, tuple)) or len(pt) != 2:
            raise ValueError("Each footprint vertex must be [x, y].")
        cleaned.append([round(float(pt[0]), 4), round(float(pt[1]), 4)])
    return cleaned


def read_nav_real_params():
    """Read current costmap & controller parameters from navigation_real.yaml."""
    with NAV_PARAMS_LOCK:
        if not os.path.exists(NAV_REAL_YAML):
            raise FileNotFoundError(f"Config file not found: {NAV_REAL_YAML}")
        with open(NAV_REAL_YAML, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}

    local_params = cfg.get("local_costmap", {}).get("local_costmap", {}).get("ros__parameters", {})
    global_params = cfg.get("global_costmap", {}).get("global_costmap", {}).get("ros__parameters", {})
    ctrl_params = cfg.get("controller_server", {}).get("ros__parameters", {})
    follow_params = ctrl_params.get("FollowPath", {})
    goal_params = ctrl_params.get("general_goal_checker", {})

    raw_fp = local_params.get("footprint") or global_params.get("footprint")
    if raw_fp:
        pts = _parse_footprint_points(raw_fp)
        half_x = max(abs(p[0]) for p in pts)
        half_y = max(abs(p[1]) for p in pts)
        fp_str = json.dumps(pts)
    else:
        r = float(local_params.get("robot_radius", 0.16))
        half_x = r
        half_y = r
        fp_str = json.dumps([[r, r], [r, -r], [-r, -r], [-r, r]])

    return {
        "footprint": fp_str,
        "half_length_x": round(half_x, 4),
        "half_width_y": round(half_y, 4),
        "local_inflation_radius": float(local_params.get("inflation_layer", {}).get("inflation_radius", 0.18)),
        "global_inflation_radius": float(global_params.get("inflation_layer", {}).get("inflation_radius", 0.18)),
        "cost_scaling_factor": float(local_params.get("inflation_layer", {}).get("cost_scaling_factor", 3.0)),
        "max_vel_x": float(follow_params.get("max_vel_x", 0.22)),
        "max_vel_theta": float(follow_params.get("max_vel_theta", 0.8)),
        "xy_goal_tolerance": float(goal_params.get("xy_goal_tolerance", 0.15)),
        "yaw_goal_tolerance": float(goal_params.get("yaw_goal_tolerance", 0.20)),
        "yaml_path": NAV_REAL_YAML,
    }


def _fmt_float(val):
    """Format a float ensuring a decimal point so ROS 2 YAML parses it as double, not int."""
    s = f"{float(val):.4f}".rstrip("0")
    return s + "0" if s.endswith(".") else s


def _replace_yaml_kv(line, key, formatted_val):
    """Replace `key: <old>` in a YAML line while preserving indentation and trailing comment."""
    m = re.match(rf"^(\s*{re.escape(key)}\s*:\s*)(.*?)(\s*(?:#.*)?)$", line)
    if not m:
        return line, False
    return f"{m.group(1)}{formatted_val}{m.group(3)}", True


def update_nav_real_params(payload):
    """Validate and update navigation_real.yaml in place, preserving comments and formatting."""
    current = read_nav_real_params()

    if payload.get("footprint"):
        pts = _parse_footprint_points(payload["footprint"])
    else:
        hx = float(payload.get("half_length_x", current["half_length_x"]))
        hy = float(payload.get("half_width_y", current["half_width_y"]))
        if not (0.03 <= hx <= 1.0 and 0.03 <= hy <= 1.0):
            raise ValueError("Footprint half-length X and half-width Y must be between 0.03 and 1.0 m.")
        pts = [[round(hx, 4), round(hy, 4)], [round(hx, 4), round(-hy, 4)],
               [round(-hx, 4), round(-hy, 4)], [round(-hx, 4), round(hy, 4)]]

    footprint_str = json.dumps(pts)
    local_inf = float(payload.get("local_inflation_radius", current["local_inflation_radius"]))
    global_inf = float(payload.get("global_inflation_radius", current["global_inflation_radius"]))
    cost_scale = float(payload.get("cost_scaling_factor", current["cost_scaling_factor"]))
    max_vx = float(payload.get("max_vel_x", current["max_vel_x"]))
    max_vt = float(payload.get("max_vel_theta", current["max_vel_theta"]))
    xy_tol = float(payload.get("xy_goal_tolerance", current["xy_goal_tolerance"]))
    yaw_tol = float(payload.get("yaw_goal_tolerance", current["yaw_goal_tolerance"]))

    for label, val, lo, hi in (
        ("local_inflation_radius", local_inf, 0.05, 2.0),
        ("global_inflation_radius", global_inf, 0.05, 2.0),
        ("cost_scaling_factor", cost_scale, 0.1, 20.0),
        ("max_vel_x", max_vx, 0.05, 1.5),
        ("max_vel_theta", max_vt, 0.1, 3.5),
        ("xy_goal_tolerance", xy_tol, 0.02, 1.0),
        ("yaw_goal_tolerance", yaw_tol, 0.02, 3.14),
    ):
        if not (lo <= val <= hi):
            raise ValueError(f"{label} must be between {lo} and {hi}.")

    with NAV_PARAMS_LOCK:
        with open(NAV_REAL_YAML, "r", encoding="utf-8") as f:
            lines = f.read().splitlines(keepends=True)

        top_section = None
        sub_section = None
        updated_lines = []

        for raw_line in lines:
            stripped = raw_line.strip()
            indent = len(raw_line) - len(raw_line.lstrip(" "))

            if stripped and not stripped.startswith("#"):
                if indent == 0 and stripped.endswith(":"):
                    top_section = stripped[:-1]
                    sub_section = None
                elif top_section == "controller_server" and indent == 4 and stripped.endswith(":"):
                    sub_section = stripped[:-1]
                elif top_section in ("local_costmap", "global_costmap"):
                    if indent == 6 and stripped.endswith(":"):
                        sub_section = stripped[:-1]
                    elif indent <= 4:
                        sub_section = None

            line = raw_line
            if top_section in ("local_costmap", "global_costmap"):
                if indent == 6:
                    if re.match(r"^\s*(footprint|robot_radius)\s*:", line):
                        indent_str = " " * indent
                        eol = "\n" if line.endswith("\n") else ""
                        line = f'{indent_str}footprint: "{footprint_str}"{eol}'
                elif indent == 8 and sub_section == "inflation_layer":
                    inf_val = local_inf if top_section == "local_costmap" else global_inf
                    line, changed = _replace_yaml_kv(line, "inflation_radius", _fmt_float(inf_val))
                    if not changed:
                        line, _ = _replace_yaml_kv(line, "cost_scaling_factor", _fmt_float(cost_scale))
            elif top_section == "controller_server" and indent == 6:
                if sub_section == "general_goal_checker":
                    line, changed = _replace_yaml_kv(line, "xy_goal_tolerance", _fmt_float(xy_tol))
                    if not changed:
                        line, _ = _replace_yaml_kv(line, "yaw_goal_tolerance", _fmt_float(yaw_tol))
                elif sub_section == "FollowPath":
                    for k, v in (
                        ("max_vel_x", _fmt_float(max_vx)),
                        ("max_speed_xy", _fmt_float(max_vx)),
                        ("max_vel_theta", _fmt_float(max_vt)),
                        ("xy_goal_tolerance", _fmt_float(xy_tol)),
                    ):
                        line, changed = _replace_yaml_kv(line, k, v)
                        if changed:
                            break
            elif top_section == "behavior_server" and indent == 4:
                line, _ = _replace_yaml_kv(line, "max_rotational_vel", _fmt_float(max_vt))
            elif top_section == "velocity_smoother" and indent == 4:
                line, changed = _replace_yaml_kv(
                    line, "max_velocity", f"[{_fmt_float(max_vx)}, 0.0, {_fmt_float(max_vt)}]"
                )
                if not changed:
                    line, _ = _replace_yaml_kv(
                        line, "min_velocity", f"[{_fmt_float(-max_vx)}, 0.0, {_fmt_float(-max_vt)}]"
                    )

            updated_lines.append(line)

        new_content = "".join(updated_lines)
        # Validate YAML syntax before writing
        yaml.safe_load(new_content)

        tmp_path = NAV_REAL_YAML + ".tmp"
        with open(tmp_path, "w", encoding="utf-8") as f:
            f.write(new_content)
        os.replace(tmp_path, NAV_REAL_YAML)

    return read_nav_real_params()


def apply_nav_params_live(params):
    """Best-effort live parameter push to active Nav2 nodes via ros2 param set."""
    commands = [
        f"ros2 param set /local_costmap/local_costmap footprint '{params['footprint']}'",
        f"ros2 param set /global_costmap/global_costmap footprint '{params['footprint']}'",
        f"ros2 param set /local_costmap/local_costmap inflation_layer.inflation_radius {params['local_inflation_radius']}",
        f"ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius {params['global_inflation_radius']}",
        f"ros2 param set /local_costmap/local_costmap inflation_layer.cost_scaling_factor {params['cost_scaling_factor']}",
        f"ros2 param set /global_costmap/global_costmap inflation_layer.cost_scaling_factor {params['cost_scaling_factor']}",
        f"ros2 param set /controller_server FollowPath.max_vel_x {params['max_vel_x']}",
        f"ros2 param set /controller_server FollowPath.max_speed_xy {params['max_vel_x']}",
        f"ros2 param set /controller_server FollowPath.max_vel_theta {params['max_vel_theta']}",
        f"ros2 param set /controller_server FollowPath.xy_goal_tolerance {params['xy_goal_tolerance']}",
        f"ros2 param set /controller_server general_goal_checker.xy_goal_tolerance {params['xy_goal_tolerance']}",
        f"ros2 param set /controller_server general_goal_checker.yaw_goal_tolerance {params['yaw_goal_tolerance']}",
    ]
    joined = " && ".join(commands)
    res = subprocess.run(
        get_bash_prefix() + joined,
        shell=True,
        executable="/bin/bash",
        capture_output=True,
        text=True,
        timeout=8,
    )
    return res.returncode == 0, (res.stderr or res.stdout or "").strip()


# ================================================================
# HTTP Server & API Dispatcher
# ================================================================
class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True

class DashboardAPIHandler(BaseHTTPRequestHandler):
    database = None
    vision = None
    proc_ctrl = None
    ros_bridge = None

    def log_message(self, format, *args):
        return  # Silence routine request logging

    def _send_cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS, DELETE")
        self.send_header("Access-Control-Allow-Headers", "Content-Type, Authorization")

    def do_OPTIONS(self):
        self.send_response(204)
        self._send_cors()
        self.end_headers()

    def _send_json(self, data, code=200):
        body = json.dumps(data).encode("utf-8")
        self.send_response(code)
        self._send_cors()
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?")[0]

        # ── Health & Telemetry ──
        if path == "/api/status":
            with self.vision.lock:
                dets = list(self.vision.latest_detections)
                fps = round(self.vision.display_fps, 1)

            with self.ros_bridge.lock:
                odom = dict(self.ros_bridge.latest_odom)

            self._send_json({
                "status": "online",
                "model_status": self.vision.model_status,
                "camera_running": self.vision.is_camera_running,
                "fps": fps,
                "odom": odom,
                "enrolled_faces_count": len(self.database.persons),
                "apps": {
                    "bringup": self.proc_ctrl.is_running("bringup"),
                    "exploration": self.proc_ctrl.is_running("exploration"),
                    "person_finder": self.proc_ctrl.is_running("person_finder"),
                    "motion_test": self.proc_ctrl.is_running("motion_test"),
                    "target_spotted": self.proc_ctrl.target_spotted,
                    "target_info": self.proc_ctrl.target_info,
                },
                "detections": dets,
            })

        # ── Face Management ──
        elif path == "/api/faces":
            self._send_json({
                "faces": self.database.get_public_list(),
                "total": len(self.database.persons),
            })

        elif path.startswith("/reference_faces/"):
            fname = os.path.basename(path)
            fpath = os.path.join(REFERENCE_FACES_DIR, fname)
            if os.path.exists(fpath):
                with open(fpath, "rb") as f:
                    data = f.read()
                self.send_response(200)
                self._send_cors()
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self._send_json({"error": "Image not found"}, 404)

        # ── Navigation Params (navigation_real.yaml) ──
        elif path == "/api/nav_params":
            try:
                params = read_nav_real_params()
                nav2_active = (
                    self.proc_ctrl.is_running("exploration")
                    or self.proc_ctrl.is_running("person_finder")
                )
                self._send_json({"success": True, "params": params, "nav2_active": nav2_active})
            except Exception as e:
                self._send_json({"success": False, "error": str(e)}, 500)

        # ── Map List ──
        elif path == "/api/maps":
            os.makedirs(MAPS_DIR, exist_ok=True)
            maps = []
            for f in sorted(os.listdir(MAPS_DIR)):
                if f.endswith(".yaml"):
                    fpath = os.path.join(MAPS_DIR, f)
                    stat = os.stat(fpath)
                    maps.append({
                        "name": f,
                        "size_bytes": stat.st_size,
                        "modified": time.strftime("%Y-%m-%d %H:%M", time.localtime(stat.st_mtime)),
                    })
            self._send_json({"maps": maps})

        # ── Application Logs ──
        elif path.startswith("/api/logs/"):
            app_key = path.replace("/api/logs/", "").strip()
            self._send_json({
                "app": app_key,
                "running": self.proc_ctrl.is_running(app_key),
                "target_spotted": self.proc_ctrl.target_spotted,
                "target_info": self.proc_ctrl.target_info,
                "logs": self.proc_ctrl.get_logs(app_key),
            })

        # ── Camera Streams ──
        elif path == "/api/stream":
            self._stream_mjpeg(use_depth=False)

        elif path == "/api/depth_stream":
            self._stream_mjpeg(use_depth=True)

        elif path == "/api/snapshot":
            with self.vision.lock:
                frame = self.vision.latest_frame
            if frame is None:
                self._send_json({"error": "Camera frame unavailable"}, 503)
                return
            ret, jpeg = cv2.imencode(".jpg", frame)
            if not ret:
                self._send_json({"error": "Failed to encode snapshot"}, 500)
                return
            data = jpeg.tobytes()
            self.send_response(200)
            self._send_cors()
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        # ── Serve Built Frontend Assets if present ──
        else:
            dist_dir = os.path.join(BASE_DIR, "dist")
            req_file = path.lstrip("/") or "index.html"
            target_path = os.path.join(dist_dir, req_file)
            if os.path.exists(target_path) and os.path.isfile(target_path):
                ext = os.path.splitext(target_path)[1]
                mime = "text/html"
                if ext == ".js": mime = "application/javascript"
                elif ext == ".css": mime = "text/css"
                elif ext in (".png", ".jpg", ".jpeg"): mime = "image/jpeg"
                elif ext == ".svg": mime = "image/svg+xml"

                with open(target_path, "rb") as f:
                    content = f.read()
                self.send_response(200)
                self._send_cors()
                self.send_header("Content-Type", mime)
                self.send_header("Content-Length", str(len(content)))
                self.end_headers()
                self.wfile.write(content)
            else:
                self._send_json({"error": "Route not found", "path": path}, 404)

    def _stream_mjpeg(self, use_depth=False):
        self.send_response(200)
        self._send_cors()
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.end_headers()

        try:
            while True:
                with self.vision.lock:
                    frame = self.vision.latest_depth_frame if use_depth else self.vision.latest_frame
                if frame is not None:
                    ret, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if ret:
                        b = jpeg.tobytes()
                        self.wfile.write(b"--frame\r\n")
                        self.send_header("Content-Type", "image/jpeg")
                        self.send_header("Content-Length", str(len(b)))
                        self.end_headers()
                        self.wfile.write(b)
                        self.wfile.write(b"\r\n")
                time.sleep(0.04)
        except (BrokenPipeError, ConnectionResetError):
            return

    def do_POST(self):
        path = self.path.split("?")[0]
        content_length = int(self.headers.get("Content-Length", 0))
        raw_body = self.rfile.read(content_length)
        body = {}
        if raw_body:
            try:
                body = json.loads(raw_body.decode("utf-8"))
            except Exception:
                body = {}

        # ── 0. Robot Hardware Bringup & ROS Bridge ──
        if path == "/api/app/bringup/start":
            ok, msg = self.proc_ctrl.start_bringup()
            self._send_json({"success": ok, "message": msg}, 200 if ok else 400)

        elif path == "/api/app/bringup/stop":
            ok = self.proc_ctrl.stop_app("bringup")
            self._send_json({"success": ok})

        # ── 1. Teleop Control ──
        elif path == "/api/teleop/cmd_vel":
            vx = float(body.get("linear_x", 0.0))
            vy = float(body.get("linear_y", 0.0))  # Mecanum strafe!
            wz = float(body.get("angular_z", 0.0))
            self.ros_bridge.publish_cmd_vel(vx, vy, wz)
            self._send_json({"success": True, "vx": vx, "vy": vy, "wz": wz})

        elif path == "/api/teleop/stop":
            self.ros_bridge.publish_cmd_vel(0.0, 0.0, 0.0)
            self._send_json({"success": True, "stopped": True})

        # ── 2. Exploration & SLAM ──
        elif path == "/api/app/exploration/start":
            return_home = bool(body.get("return_home", True))
            ok, msg = self.proc_ctrl.start_exploration(return_home=return_home)
            self._send_json({"success": ok, "message": msg}, 200 if ok else 400)

        elif path == "/api/app/exploration/stop":
            ok = self.proc_ctrl.stop_app("exploration")
            self._send_json({"success": ok})

        elif path == "/api/app/exploration/pause_resume":
            resume = bool(body.get("resume", True))
            ok, msg = self.proc_ctrl.pause_resume_exploration(resume)
            self._send_json({"success": ok, "message": msg})

        elif path == "/api/map/save":
            map_name = body.get("name", "my_new_map")
            ok, msg = self.proc_ctrl.save_map(map_name)
            self._send_json({"success": ok, "message": msg}, 200 if ok else 500)

        # ── 3. Face Enrollment & Management ──
        elif path == "/api/faces/enroll":
            name = body.get("name", "").strip()
            image_b64 = body.get("image", "")

            if not name:
                self._send_json({"success": False, "error": "Name is required"}, 400)
                return

            if image_b64:
                try:
                    if "," in image_b64:
                        image_b64 = image_b64.split(",")[1]
                    img_bytes = base64.b64decode(image_b64)
                    np_arr = np.frombuffer(img_bytes, np.uint8)
                    image_bgr = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
                except Exception as e:
                    self._send_json({"success": False, "error": f"Invalid image: {e}"}, 400)
                    return
            else:
                with self.vision.lock:
                    image_bgr = self.vision.latest_frame
                if image_bgr is None:
                    self._send_json({"success": False, "error": "No camera frame to capture"}, 400)
                    return

            ok, res = self.database.add_person(name, image_bgr, self.vision.face_app)
            self._send_json({"success": ok, "person": res})

        elif path == "/api/faces/delete":
            person_id = body.get("id", "")
            ok = self.database.delete_person(person_id)
            self._send_json({"success": ok})

        # ── 4. Person Search Application ──
        elif path == "/api/app/person_finder/start":
            map_name = body.get("map", "my_new_map.yaml")
            spacing = float(body.get("spacing", 0.5))
            min_wall_dist = float(body.get("min_wall_dist", 0.3))
            spin_at_start = bool(body.get("spin_at_start", True))
            start_spin_dist = float(body.get("start_spin_dist", 3.14))
            spin_corners_only = bool(body.get("spin_corners_only", True))
            return_home = bool(body.get("return_home", True))

            ok, msg = self.proc_ctrl.start_person_finder(
                map_name=map_name,
                spacing=spacing,
                min_wall_dist=min_wall_dist,
                spin_at_start=spin_at_start,
                start_spin_dist=start_spin_dist,
                spin_corners_only=spin_corners_only,
                return_home=return_home,
            )
            self._send_json({"success": ok, "message": msg}, 200 if ok else 400)

        elif path == "/api/app/person_finder/stop":
            ok = self.proc_ctrl.stop_app("person_finder")
            self._send_json({"success": ok})

        elif path == "/api/app/person_finder/reset":
            self.proc_ctrl.reset_target()
            if self.ros_bridge:
                self.ros_bridge.clear_person_markers()
            with self.vision.lock:
                self.vision.latest_detections = []
            self._send_json({"success": True, "message": "Person search reset."})

        # ── 5. Motion Test ──
        elif path == "/api/motion_test/start":
            test_type = body.get("test", "forward")
            value = float(body.get("value", 0.5))
            ok, msg = self.proc_ctrl.start_motion_test(test_type, value)
            self._send_json({"success": ok, "message": msg}, 200 if ok else 400)

        elif path == "/api/motion_test/stop":
            ok = self.proc_ctrl.stop_app("motion_test")
            self.ros_bridge.publish_cmd_vel(0.0, 0.0, 0.0)
            self._send_json({"success": ok})

        # ── 6. Navigation Params (navigation_real.yaml) ──
        elif path == "/api/nav_params":
            try:
                updated = update_nav_real_params(body)
                apply_live = bool(body.get("apply_live", True))
                nav2_active = (
                    self.proc_ctrl.is_running("exploration")
                    or self.proc_ctrl.is_running("person_finder")
                )
                live_applied = False
                live_msg = ""
                if apply_live and nav2_active:
                    try:
                        live_applied, live_msg = apply_nav_params_live(updated)
                    except Exception as live_err:
                        live_msg = str(live_err)

                msg = "Saved to navigation_real.yaml."
                if nav2_active and apply_live:
                    msg += " Applied live to active Nav2 nodes." if live_applied else " (Restart Nav2 if live param update timed out.)"
                self._send_json({
                    "success": True,
                    "params": updated,
                    "nav2_active": nav2_active,
                    "live_applied": live_applied,
                    "live_detail": live_msg,
                    "message": msg,
                })
            except Exception as e:
                self._send_json({"success": False, "error": str(e)}, 400)

        elif path == "/api/nav/return_home":
            source = body.get("source")
            ok, msg = self.proc_ctrl.return_to_home(app_key=source)
            self._send_json({"success": ok, "message": msg}, 200 if ok else 400)

        else:
            self._send_json({"error": "Route not found", "path": path}, 404)


# ================================================================
# Main Launcher
# ================================================================
def main():
    parser = argparse.ArgumentParser(description="AGV Central Dashboard Backend Service")
    parser.add_argument("--host", type=str, default=DEFAULT_HTTP_HOST, help="HTTP host (0.0.0.0)")
    parser.add_argument("--port", type=int, default=DEFAULT_HTTP_PORT, help="HTTP port (5001)")
    parser.add_argument("--with-bringup", action="store_true", help="Auto launch robot hardware bringup & rosbridge")
    args = parser.parse_args()

    print("\n=======================================================")
    print(" >>> AGV CENTRAL DASHBOARD BACKEND SERVICE <<<")
    print(f" Reference Faces: {REFERENCE_FACES_DIR}")
    print(f" Maps Directory:  {MAPS_DIR}")
    print(f" HTTP Endpoint:   http://{args.host}:{args.port}")
    if args.with_bringup:
        print(" Auto-Bringup:    ENABLED (Hardware Bringup + ROS Bridge)")
    print("=======================================================\n")

    database = FaceDatabase()
    ros_bridge = DashboardRosNode()
    proc_ctrl = ProcessController(ros_bridge=ros_bridge)
    vision = VisionStreamEngine(database, ros_bridge=ros_bridge, proc_ctrl=proc_ctrl)

    DashboardAPIHandler.database = database
    DashboardAPIHandler.vision = vision
    DashboardAPIHandler.proc_ctrl = proc_ctrl
    DashboardAPIHandler.ros_bridge = ros_bridge

    if args.with_bringup:
        proc_ctrl.start_bringup()

    server = ThreadingHTTPServer((args.host, args.port), DashboardAPIHandler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[BACKEND] Stopping all running applications...")
        proc_ctrl.stop_app("bringup")
        proc_ctrl.stop_app("exploration")
        proc_ctrl.stop_app("person_finder")
        proc_ctrl.stop_app("motion_test")
        vision.stop_signal.set()
        server.server_close()
        print("[BACKEND] Shutdown complete.")

if __name__ == "__main__":
    main()
