import argparse
import os
import threading
import time
from collections import deque

import cv2
import numpy as np
from insightface.app import FaceAnalysis


# ================================================================
# Configuration
# ================================================================

FRAME_WIDTH = 1280
FRAME_HEIGHT = 720
FRAME_FPS = 30


REALSENSE_COLOR_WIDTH = 640
REALSENSE_COLOR_HEIGHT = 480
REALSENSE_COLOR_FPS = 30

REALSENSE_DEPTH_WIDTH = 640
REALSENSE_DEPTH_HEIGHT = 480
REALSENSE_DEPTH_FPS = 30

# REALSENSE_COLOR_WIDTH = 1280
# REALSENSE_COLOR_HEIGHT = 720
# REALSENSE_COLOR_FPS = 15

# REALSENSE_DEPTH_WIDTH = 1280
# REALSENSE_DEPTH_HEIGHT = 720
# # 720p depth on the D435i is supported, but only at 6 fps.
# REALSENSE_DEPTH_FPS = 6

LAPTOP_CAMERA_INDEX = 0

REFERENCE_IMAGE_FOLDER = "reference_faces"
PERSON_NAME = "Match"

# ArcFace cosine similarity threshold.
# Lower this if you get 'Unknown' on a real face (live cam scores tend to be
# lower than reference due to angle/lighting differences).
# Typical range: 0.15 (lenient) to 0.40 (strict).
MATCH_THRESHOLD = 0.40

# Run face detection and recognition once every N frames.
# 6 frames @ 30 FPS = ~5 FPS inference rate, which cuts GPU power and heat by 60%+
# while cached annotations smoothly update on all 30 FPS video frames.
PROCESS_EVERY_N_FRAMES = 6

# Smaller detector size gives much better CPU/GPU performance.
DETECTION_SIZE = (640, 480)

# Temporal voting reduces unstable matching.
MATCH_HISTORY_LEN = 1
MATCH_VOTE_THRESHOLD = 1

# RealSense depth display window (disabled by default on headless Jetson).
SHOW_DEPTH = False

# Resize the recognition input before processing.
# 1.0 means original 640x480.
# Use 0.75 or 0.5 for additional performance.
PROCESSING_SCALE = 1.0

# Show calculated display FPS.
SHOW_FPS = True


# ================================================================
# InsightFace model setup
# ================================================================

def create_face_analyzer(device="auto"):
    """
    Loads InsightFace using GPU (CUDA on Jetson Tegra) if available,
    or falls back gracefully to CPU.
    """
    try:
        import onnxruntime as ort
        available_providers = ort.get_available_providers()
    except Exception:
        available_providers = ["CPUExecutionProvider"]

    use_gpu = False
    providers = []

    if device in ("auto", "gpu"):
        # Use CUDAExecutionProvider on Jetson Tegra.
        # Note: Do not include TensorrtExecutionProvider here because InsightFace
        # passes default options that trigger a 'trt_detailed_build_log' type error in ORT 1.24.
        # CUDAExecutionProvider runs directly on Tegra CUDA cores with zero errors and low power.
        if "CUDAExecutionProvider" in available_providers:
            use_gpu = True
            providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        elif device == "gpu":
            print(f"[WARN] GPU requested but CUDAExecutionProvider not found in ONNX Runtime.")
            print(f"       Available providers: {available_providers}")
            print(f"       Falling back to CPUExecutionProvider.")
            providers = ["CPUExecutionProvider"]
        else:
            print(f"[INFO] CUDAExecutionProvider not found ({available_providers}). Using CPU.")
            providers = ["CPUExecutionProvider"]
    else:
        providers = ["CPUExecutionProvider"]

    ctx_id = 0 if use_gpu else -1

    print(f"[MODEL] Initializing InsightFace with providers={providers}, ctx_id={ctx_id}...")

    face_app = FaceAnalysis(
        name="buffalo_l",
        allowed_modules=["detection", "recognition"],
        providers=providers,
    )

    face_app.prepare(
        ctx_id=ctx_id,
        det_size=DETECTION_SIZE,
        det_thresh=0.55,
    )

    if use_gpu:
        print("[MODEL] InsightFace is running on GPU (Jetson Orin Nano Tegra / CUDA).")
    else:
        print("[MODEL] InsightFace is running on CPU.")

    return face_app


# ================================================================
# Embedding utilities
# ================================================================

def normalize_embedding(embedding):
    """
    L2-normalizes an embedding.
    """

    embedding = np.asarray(embedding, dtype=np.float32)
    norm = np.linalg.norm(embedding)

    if norm == 0:
        return embedding

    return embedding / norm


def cosine_similarity(embedding_a, embedding_b):
    """
    Computes cosine similarity between two normalized embeddings.
    """

    return float(np.dot(embedding_a, embedding_b))


def get_face_3d_position(depth_frame, bbox, rs_module=None):
    """
    Converts the face bounding box center into a 3D coordinate (x, y, z) and distance (m)
    using the aligned depth frame. Supports both native pyrealsense2 depth frames and
    NumPy depth arrays (e.g. from ROS 2 16UC1 or 32FC1 depth topics).
    """

    if depth_frame is None:
        return None

    left, top, right, bottom = bbox

    center_x = int((left + right) / 2)
    center_y = int((top + bottom) / 2)

    # Determine frame width and height
    if isinstance(depth_frame, np.ndarray):
        frame_height, frame_width = depth_frame.shape[:2]
    elif hasattr(depth_frame, "get_width") and hasattr(depth_frame, "get_height"):
        frame_width = depth_frame.get_width()
        frame_height = depth_frame.get_height()
    else:
        return None

    if center_x < 0 or center_y < 0:
        return None

    if center_x >= frame_width or center_y >= frame_height:
        return None

    # Determine adaptive sampling window around face center to avoid dropouts
    face_w = max(1, right - left)
    face_h = max(1, bottom - top)
    radius = max(2, min(15, min(face_w, face_h) // 10))

    depth_meters = 0.0

    if isinstance(depth_frame, np.ndarray):
        y1 = max(0, center_y - radius)
        y2 = min(frame_height, center_y + radius + 1)
        x1 = max(0, center_x - radius)
        x2 = min(frame_width, center_x + radius + 1)
        patch = depth_frame[y1:y2, x1:x2]

        if patch.dtype == np.uint16:
            # 16-bit millimeter depth (e.g., RealSense 16UC1 topic)
            valid = patch[(patch > 100) & (patch < 12000)]
            if len(valid) > 0:
                depth_meters = float(np.median(valid)) / 1000.0
            else:
                center_val = float(depth_frame[center_y, center_x])
                if 100 < center_val < 12000:
                    depth_meters = center_val / 1000.0
        else:
            # Float depth in meters
            valid = patch[(patch > 0.1) & (patch < 12.0)]
            if len(valid) > 0:
                depth_meters = float(np.median(valid))
            else:
                center_val = float(depth_frame[center_y, center_x])
                if 0.1 < center_val < 12.0:
                    depth_meters = center_val

    elif hasattr(depth_frame, "get_distance"):
        # Native pyrealsense2 depth frame
        center_dist = depth_frame.get_distance(center_x, center_y)
        if 0.1 < center_dist < 12.0:
            depth_meters = float(center_dist)
        else:
            # Sample neighborhood around center if single-pixel was invalid
            samples = []
            step = max(1, radius // 2)
            for dy in range(-radius, radius + 1, step):
                for dx in range(-radius, radius + 1, step):
                    sx = center_x + dx
                    sy = center_y + dy
                    if 0 <= sx < frame_width and 0 <= sy < frame_height:
                        d = depth_frame.get_distance(sx, sy)
                        if 0.1 < d < 12.0:
                            samples.append(d)
            if samples:
                depth_meters = float(np.median(samples))

    if depth_meters <= 0.05:
        return None

    # Deprojection to 3D camera coordinates (x: right, y: down, z: forward in meters)
    x = None
    y = None
    z = None

    if rs_module is not None and hasattr(depth_frame, "get_profile"):
        try:
            intrinsics = depth_frame.get_profile().as_video_stream_profile().intrinsics
            point = rs_module.rs2_deproject_pixel_to_point(
                intrinsics,
                [float(center_x), float(center_y)],
                float(depth_meters),
            )
            x = float(point[0])
            y = float(point[1])
            z = float(point[2])
        except Exception:
            x, y, z = None, None, None

    if x is None or y is None or z is None:
        # Pinhole projection model using RealSense D435i optical calibration (640x480 baseline)
        scale_x = frame_width / 640.0
        scale_y = frame_height / 480.0
        fx = 604.609 * scale_x
        fy = 604.523 * scale_y
        cx = 327.637 * scale_x
        cy = 244.241 * scale_y

        x = float((center_x - cx) * depth_meters / fx)
        y = float((center_y - cy) * depth_meters / fy)
        z = float(depth_meters)

    distance = float(np.sqrt(x**2 + y**2 + z**2))

    return {
        "x": x,
        "y": y,
        "z": z,
        "depth": float(depth_meters),
        "distance": distance,
        "center_pixel": (center_x, center_y),
    }


def list_realsense_supported_modes():
    """
    Prints the supported RealSense stream profiles for the connected camera.
    """

    try:
        import pyrealsense2 as rs
    except ImportError:
        print("[ERROR] pyrealsense2 is not installed.")
        print("[INFO] Install it using:")
        print("       pip install pyrealsense2")
        return

    context = rs.context()
    devices = context.query_devices()

    if len(devices) == 0:
        print("[ERROR] No RealSense device found.")
        return

    print("[INFO] Connected RealSense devices:")

    for device in devices:
        device_name = device.get_info(rs.camera_info.name)
        serial_number = device.get_info(rs.camera_info.serial_number)
        print(f"\n[DEVICE] {device_name} (serial: {serial_number})")

        seen_modes = set()

        for sensor in device.query_sensors():
            sensor_name = sensor.get_info(rs.camera_info.name)
            print(f"  [SENSOR] {sensor_name}")

            try:
                profiles = sensor.get_stream_profiles()
            except Exception as error:
                print(f"    [WARN] Could not query profiles: {error}")
                continue

            for profile in profiles:
                try:
                    video_profile = profile.as_video_stream_profile()
                except Exception:
                    continue

                stream_type = profile.stream_type().name
                stream_format = profile.format().name
                width = video_profile.width()
                height = video_profile.height()
                fps = video_profile.fps()

                mode_key = (stream_type, width, height, fps, stream_format)

                if mode_key in seen_modes:
                    continue

                seen_modes.add(mode_key)

                print(
                    f"    {stream_type:8s} "
                    f"{width}x{height} @ {fps} fps "
                    f"({stream_format})"
                )


# ================================================================
# Reference face loading
# ================================================================

def load_reference_encodings(folder_path, face_app):
    """
    Loads face embeddings from images stored in the reference folder.
    """

    if not os.path.isdir(folder_path):
        print(f"[WARN] Folder '{folder_path}' does not exist.")
        print("[WARN] Create it and add reference face images.")
        return []

    reference_encodings = []

    supported_extensions = (
        ".jpg",
        ".jpeg",
        ".png",
        ".bmp",
        ".webp",
    )

    for filename in sorted(os.listdir(folder_path)):
        if not filename.lower().endswith(supported_extensions):
            continue

        image_path = os.path.join(folder_path, filename)
        image = cv2.imread(image_path)

        if image is None:
            print(f"[WARN] Could not read '{filename}'.")
            continue

        try:
            faces = face_app.get(image)
        except Exception as error:
            print(
                f"[WARN] Face processing failed for "
                f"'{filename}': {error}"
            )
            continue

        if len(faces) == 0:
            print(f"[WARN] No face detected in '{filename}'.")
            continue

        if len(faces) > 1:
            print(
                f"[WARN] Multiple faces found in '{filename}'. "
                "Using the largest face."
            )

            faces = sorted(
                faces,
                key=lambda face: (
                    (face.bbox[2] - face.bbox[0])
                    * (face.bbox[3] - face.bbox[1])
                ),
                reverse=True,
            )

        embedding = faces[0].normed_embedding

        if embedding is None:
            print(
                f"[WARN] No recognition embedding produced "
                f"for '{filename}'."
            )
            continue

        reference_encodings.append(
            normalize_embedding(embedding)
        )

        print(f"[INFO] Loaded reference: {filename}")

    print(
        f"[INFO] Total reference embeddings: "
        f"{len(reference_encodings)}"
    )

    return reference_encodings


# ================================================================
# Face processing
# ================================================================

def get_tracking_key(bbox, original_scale):
    """
    Produces a lightweight tracking key based on face location.
    """

    left, top, right, bottom = bbox

    left = int(left / original_scale)
    top = int(top / original_scale)
    right = int(right / original_scale)
    bottom = int(bottom / original_scale)

    center_x = (left + right) // 2
    center_y = (top + bottom) // 2

    # Larger cells make the identity history less sensitive
    # to small face movements.
    return center_x // 80, center_y // 80


def recognize_faces(
    frame,
    face_app,
    reference_encodings,
    match_histories,
    depth_frame=None,
    rs_module=None,
):
    """
    Runs face detection and ArcFace matching.

    Returns annotations rather than drawing directly, allowing the same
    annotations to be displayed on later camera frames.
    """
    annotations = []

    if PROCESSING_SCALE != 1.0:
        processing_frame = cv2.resize(
            frame,
            None,
            fx=PROCESSING_SCALE,
            fy=PROCESSING_SCALE,
            interpolation=cv2.INTER_LINEAR,
        )
    else:
        processing_frame = frame

    try:
        faces = face_app.get(processing_frame)
    except Exception as error:
        print(f"[WARN] Face inference failed: {error}")
        return annotations

    current_keys = set()

    frame_height, frame_width = frame.shape[:2]

    for face in faces:
        if face.normed_embedding is None:
            continue

        scaled_bbox = face.bbox.astype(float)

        tracking_key = get_tracking_key(
            scaled_bbox,
            PROCESSING_SCALE,
        )

        current_keys.add(tracking_key)

        embedding = normalize_embedding(
            face.normed_embedding
        )

        if reference_encodings:
            similarities = [
                cosine_similarity(embedding, reference)
                for reference in reference_encodings
            ]
            best_similarity = max(similarities)
            raw_match = best_similarity >= MATCH_THRESHOLD
        else:
            best_similarity = 0.0
            raw_match = False

        if tracking_key not in match_histories:
            match_histories[tracking_key] = deque(
                maxlen=MATCH_HISTORY_LEN
            )

        match_histories[tracking_key].append(raw_match)

        positive_votes = sum(
            match_histories[tracking_key]
        )

        stable_match = (
            positive_votes >= MATCH_VOTE_THRESHOLD
        )

        left = int(scaled_bbox[0] / PROCESSING_SCALE)
        top = int(scaled_bbox[1] / PROCESSING_SCALE)
        right = int(scaled_bbox[2] / PROCESSING_SCALE)
        bottom = int(scaled_bbox[3] / PROCESSING_SCALE)

        left = max(0, min(left, frame_width - 1))
        top = max(0, min(top, frame_height - 1))
        right = max(0, min(right, frame_width - 1))
        bottom = max(0, min(bottom, frame_height - 1))

        face_3d_position = get_face_3d_position(
            depth_frame=depth_frame,
            bbox=(left, top, right, bottom),
            rs_module=rs_module,
        )

        # Show active votes out of max history length: e.g., [3/5]
        votes_info = f"[{positive_votes}/{MATCH_HISTORY_LEN}]"
        name_str = PERSON_NAME if stable_match else "Unknown"
        color = (0, 255, 0) if stable_match else (0, 0, 255)

        line1 = f"{name_str} ({best_similarity:.2f}) {votes_info}"

        if face_3d_position is not None:
            line2 = (
                f"XYZ=({face_3d_position['x']:+.2f}, "
                f"{face_3d_position['y']:+.2f}, "
                f"{face_3d_position['z']:.2f})m "
                f"Dist={face_3d_position['distance']:.2f}m"
            )
            full_label = f"{line1} | {line2}"
            lines = [line1, line2]
        else:
            full_label = line1
            lines = [line1]

        annotations.append(
            {
                "bbox": (left, top, right, bottom),
                "label": full_label,
                "lines": lines,
                "color": color,
                "position_3d": face_3d_position,
                "name": name_str,
                "similarity": float(best_similarity),
                "is_match": bool(stable_match),
            }
        )

    stale_keys = [
        key
        for key in match_histories
        if key not in current_keys
    ]

    for key in stale_keys:
        del match_histories[key]

    return annotations


def draw_annotations(frame, annotations):
    """
    Draws cached face boxes, 3D target coordinates, and multi-line labels on the camera frame.
    """

    result_frame = frame.copy()
    frame_h, frame_w = result_frame.shape[:2]

    for annotation in annotations:
        left, top, right, bottom = annotation["bbox"]
        lines = annotation.get("lines")
        if not lines:
            label = annotation.get("label", "")
            lines = label.split(" | ") if " | " in label else [label]
        color = annotation.get("color", (0, 255, 0))

        # 1. Face bounding box
        cv2.rectangle(
            result_frame,
            (left, top),
            (right, bottom),
            color,
            2,
        )

        # 2. 3D face center indicator
        pos_3d = annotation.get("position_3d")
        if pos_3d is not None and "center_pixel" in pos_3d:
            cx, cy = pos_3d["center_pixel"]
            if 0 <= cx < frame_w and 0 <= cy < frame_h:
                cv2.circle(result_frame, (cx, cy), 4, (0, 255, 255), -1)
                cv2.circle(result_frame, (cx, cy), 8, (0, 255, 255), 1)

        # 3. Text sizing and multi-line background badge
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.55
        thickness = 2
        line_spacing = 6

        line_metrics = [
            cv2.getTextSize(line, font, font_scale, thickness)
            for line in lines
        ]

        max_text_w = max(m[0][0] for m in line_metrics)
        total_text_h = sum(m[0][1] + line_spacing for m in line_metrics)

        badge_w = max_text_w + 14
        badge_h = total_text_h + 8

        # Place badge above bounding box if space permits, else below
        if top - badge_h >= 5:
            badge_top = top - badge_h
        else:
            badge_top = min(frame_h - badge_h - 2, bottom + 5)

        badge_left = max(0, min(frame_w - badge_w - 2, left))
        badge_right = min(frame_w - 1, badge_left + badge_w)
        badge_bottom = min(frame_h - 1, badge_top + badge_h)

        # Draw filled background rectangle
        cv2.rectangle(
            result_frame,
            (badge_left, badge_top),
            (badge_right, badge_bottom),
            color,
            cv2.FILLED,
        )

        # Draw lines of text
        curr_y = badge_top + 4
        for idx, line in enumerate(lines):
            text_w, text_h = line_metrics[idx][0]
            curr_y += text_h
            cv2.putText(
                result_frame,
                line,
                (badge_left + 7, curr_y),
                font,
                font_scale,
                (255, 255, 255),
                thickness,
                cv2.LINE_AA,
            )
            curr_y += line_spacing

    return result_frame


def draw_system_information(
    frame,
    display_fps,
    inference_fps,
):
    """
    Draws display and inference information.
    """

    if SHOW_FPS:
        cv2.putText(
            frame,
            f"Display FPS: {display_fps:.1f}",
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 0),
            2,
            cv2.LINE_AA,
        )

        cv2.putText(
            frame,
            f"Recognition FPS: {inference_fps:.1f}",
            (10, 50),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 0),
            2,
            cv2.LINE_AA,
        )

    cv2.putText(
        frame,
        "Press Q to exit",
        (10, frame.shape[0] - 15),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )


# ================================================================
# Laptop webcam
# ================================================================

def run_laptop_camera(
    face_app,
    reference_encodings,
    camera_index=0,
    show_window=False,
):
    """
    Runs optimized face recognition using the laptop webcam.
    """

    print(
        f"[CAMERA] Opening laptop camera index "
        f"{camera_index}..."
    )

    if os.name == "nt":
        capture = cv2.VideoCapture(
            camera_index,
            cv2.CAP_DSHOW,
        )
    else:
        capture = cv2.VideoCapture(camera_index)

    capture.set(
        cv2.CAP_PROP_FRAME_WIDTH,
        FRAME_WIDTH,
    )
    capture.set(
        cv2.CAP_PROP_FRAME_HEIGHT,
        FRAME_HEIGHT,
    )
    capture.set(
        cv2.CAP_PROP_FPS,
        FRAME_FPS,
    )

    # Reduces internal camera buffering where supported.
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    if not capture.isOpened():
        print("[ERROR] Could not open laptop webcam.")
        return

    match_histories = {}
    cached_annotations = []

    frame_number = 0

    display_fps = 0.0
    inference_fps = 0.0

    display_frame_count = 0
    display_timer = time.perf_counter()

    print("[SYSTEM] Laptop camera running.")
    if show_window:
        print("[SYSTEM] Press 'q' in display window to exit.")
    else:
        print("[SYSTEM] Running in headless mode (no OpenCV GUI window). Press Ctrl+C to exit.")

    try:
        while True:
            success, frame = capture.read()

            if not success or frame is None:
                continue

            frame_number += 1
            display_frame_count += 1

            if (
                frame_number == 1
                or frame_number % PROCESS_EVERY_N_FRAMES == 0
            ):
                inference_start = time.perf_counter()

                cached_annotations = recognize_faces(
                    frame=frame,
                    face_app=face_app,
                    reference_encodings=reference_encodings,
                    match_histories=match_histories,
                )

                inference_time = (
                    time.perf_counter()
                    - inference_start
                )

                if inference_time > 0:
                    inference_fps = 1.0 / inference_time

                if not show_window and cached_annotations:
                    for ann in cached_annotations:
                        print(f"[FACE] {ann['lines'][0]}")

            current_time = time.perf_counter()
            display_elapsed = current_time - display_timer

            if display_elapsed >= 1.0:
                display_fps = (
                    display_frame_count / display_elapsed
                )

                display_frame_count = 0
                display_timer = current_time

            if show_window:
                result_frame = draw_annotations(
                    frame,
                    cached_annotations,
                )

                if not reference_encodings:
                    cv2.putText(
                        result_frame,
                        "No reference images loaded",
                        (10, 80),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (0, 165, 255),
                        2,
                        cv2.LINE_AA,
                    )

                draw_system_information(
                    result_frame,
                    display_fps,
                    inference_fps,
                )

                try:
                    cv2.imshow(
                        "Laptop Camera - Face Recognition",
                        result_frame,
                    )

                    key = cv2.waitKey(1) & 0xFF

                    if key == ord("q"):
                        break
                except Exception:
                    pass
            else:
                time.sleep(0.001)

    except KeyboardInterrupt:
        print("\n[SYSTEM] Keyboard interruption received.")

    finally:
        print("[CAMERA] Closing laptop webcam...")
        capture.release()
        if show_window:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        print("[SYSTEM] Laptop camera closed.")


# ================================================================
# Map Transformation & 3D RViz Marker Tracking
# ================================================================

class PersonMapTracker:
    """
    Transforms detected 3D face coordinates from camera_color_optical_frame
    into the map (or odom / base_link) frame, broadcasts dynamic TF transforms,
    and publishes 3D visualization markers for RViz.
    """
    def __init__(self, node, target_frame="map", stop_on_match=False):
        self.node = node
        self.target_frame = target_frame
        self.stop_on_match = stop_on_match
        self.match_count = 0
        self.last_stop_cmd_t = 0.0

        import tf2_ros
        import tf2_geometry_msgs
        from geometry_msgs.msg import PointStamped, TransformStamped, Twist
        from std_msgs.msg import Bool
        from visualization_msgs.msg import Marker, MarkerArray

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self.node)

        self.marker_pub = self.node.create_publisher(
            MarkerArray, "camera/face_recognition/person_markers", 10
        )
        self.map_pose_pub = self.node.create_publisher(
            PointStamped, "camera/face_recognition/person_map_pose", 10
        )
        self.cmd_vel_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.explore_resume_pub = self.node.create_publisher(Bool, "explore/resume", 10)

    def process_annotations(self, annotations, stamp, camera_frame="camera_color_optical_frame"):
        import rclpy.duration
        import rclpy.time
        from geometry_msgs.msg import PointStamped, TransformStamped, Twist
        from std_msgs.msg import Bool
        from visualization_msgs.msg import Marker, MarkerArray

        if not annotations:
            return

        marker_array = MarkerArray()
        timeout = rclpy.duration.Duration(seconds=0.08)

        for idx, ann in enumerate(annotations):
            pos_3d = ann.get("position_3d")
            if not pos_3d:
                continue

            pt_cam = PointStamped()
            # Time 0 (latest transform) prevents extrapolation-into-the-future TF lookup errors
            pt_cam.header.stamp = rclpy.time.Time().to_msg()
            pt_cam.header.frame_id = camera_frame
            pt_cam.point.x = float(pos_3d["x"])
            pt_cam.point.y = float(pos_3d["y"])
            pt_cam.point.z = float(pos_3d["z"])

            # Attempt transform: map -> odom -> base_link
            pt_target = None
            resolved_frame = None
            candidate_frames = [self.target_frame]
            for fallback in ("odom", "base_link"):
                if fallback not in candidate_frames:
                    candidate_frames.append(fallback)

            for frame in candidate_frames:
                try:
                    if self.tf_buffer.can_transform(frame, camera_frame, rclpy.time.Time(), timeout=timeout):
                        pt_target = self.tf_buffer.transform(pt_cam, frame, timeout=timeout)
                        resolved_frame = frame
                        break
                except Exception:
                    continue

            name = ann.get("name", "Unknown")
            is_match = ann.get("is_match", False)
            similarity = ann.get("similarity", 0.0)

            if pt_target is not None:
                # 1. Publish PointStamped in map coordinates
                pt_target.header.stamp = stamp
                self.map_pose_pub.publish(pt_target)

                # 2. Dynamic TF transform: parent_frame -> person_<name>
                tf_name = f"person_{name.lower().replace(' ', '_')}"
                t = TransformStamped()
                t.header.stamp = stamp
                t.header.frame_id = resolved_frame
                t.child_frame_id = tf_name
                t.transform.translation.x = float(pt_target.point.x)
                t.transform.translation.y = float(pt_target.point.y)
                t.transform.translation.z = float(pt_target.point.z)
                t.transform.rotation.w = 1.0
                self.tf_broadcaster.sendTransform(t)

                if is_match:
                    self.match_count += 1
                    if self.match_count % 3 == 1:
                        print(
                            f"\n>>> [TARGET FOUND IN MAP] Person '{name}' ({similarity:.2f}) at "
                            f"{resolved_frame}: X={pt_target.point.x:+.2f}m, "
                            f"Y={pt_target.point.y:+.2f}m, Z={pt_target.point.z:+.2f}m! <<<\n"
                        )
                    if self.stop_on_match:
                        # Halt robot exploration when target person is found
                        now_t = time.perf_counter()
                        if now_t - self.last_stop_cmd_t > 0.5:
                            self.last_stop_cmd_t = now_t
                            stop_twist = Twist()
                            self.cmd_vel_pub.publish(stop_twist)
                            pause_msg = Bool()
                            pause_msg.data = False
                            self.explore_resume_pub.publish(pause_msg)

                # 3. Publish 3D Markers for RViz
                cyl = Marker()
                cyl.header.frame_id = resolved_frame
                cyl.header.stamp = stamp
                cyl.ns = "people_marker"
                cyl.id = idx * 2
                cyl.type = Marker.CYLINDER
                cyl.action = Marker.ADD
                cyl.pose.position.x = float(pt_target.point.x)
                cyl.pose.position.y = float(pt_target.point.y)
                cyl.pose.position.z = max(0.4, float(pt_target.point.z) / 2.0)
                cyl.pose.orientation.w = 1.0
                cyl.scale.x = 0.35
                cyl.scale.y = 0.35
                cyl.scale.z = 1.2
                if is_match:
                    cyl.color.r = 0.0
                    cyl.color.g = 1.0
                    cyl.color.b = 0.0
                    cyl.color.a = 0.85
                else:
                    cyl.color.r = 0.2
                    cyl.color.g = 0.7
                    cyl.color.b = 1.0
                    cyl.color.a = 0.5
                cyl.lifetime = rclpy.duration.Duration(seconds=3.0).to_msg()
                marker_array.markers.append(cyl)

                txt = Marker()
                txt.header.frame_id = resolved_frame
                txt.header.stamp = stamp
                txt.ns = "people_labels"
                txt.id = idx * 2 + 1
                txt.type = Marker.TEXT_VIEW_FACING
                txt.action = Marker.ADD
                txt.pose.position.x = float(pt_target.point.x)
                txt.pose.position.y = float(pt_target.point.y)
                txt.pose.position.z = float(pt_target.point.z) + 0.35
                txt.pose.orientation.w = 1.0
                txt.scale.z = 0.25
                txt.text = f"{'[FOUND] ' if is_match else ''}{name} ({similarity:.2f})"
                if is_match:
                    txt.color.r = 0.1
                    txt.color.g = 1.0
                    txt.color.b = 0.1
                else:
                    txt.color.r = 1.0
                    txt.color.g = 1.0
                    txt.color.b = 1.0
                txt.color.a = 1.0
                txt.lifetime = rclpy.duration.Duration(seconds=3.0).to_msg()
                marker_array.markers.append(txt)

        if marker_array.markers:
            self.marker_pub.publish(marker_array)


# ================================================================
# Intel RealSense D435i
# ================================================================

def run_realsense_camera(
    face_app,
    reference_encodings,
    show_window=False,
    publish_fps=5.0,
    enable_raw=False,
    target_frame="map",
    stop_on_match=False,
):
    """
    Runs optimized face recognition using RealSense color frames.

    Depth frames are displayed only when SHOW_DEPTH is True and show_window is True.
    """

    try:
        import pyrealsense2 as rs
    except ImportError:
        print("[ERROR] pyrealsense2 is not installed.")
        print("[INFO] Install it using:")
        print("       pip install pyrealsense2")
        return

    print("[CAMERA] Starting Intel RealSense D435i...")

    pipeline = rs.pipeline()
    config = rs.config()

    config.enable_stream(
        rs.stream.color,
        REALSENSE_COLOR_WIDTH,
        REALSENSE_COLOR_HEIGHT,
        rs.format.bgr8,
        REALSENSE_COLOR_FPS,
    )

    # Always enable depth stream for 3D face coordinate estimation
    config.enable_stream(
        rs.stream.depth,
        REALSENSE_DEPTH_WIDTH,
        REALSENSE_DEPTH_HEIGHT,
        rs.format.z16,
        REALSENSE_DEPTH_FPS,
    )

    pipeline_started = False

    try:
        profile = pipeline.start(config)
        pipeline_started = True

        device = profile.get_device()
        device_name = device.get_info(
            rs.camera_info.name
        )

        print(f"[CAMERA] Connected device: {device_name}")

        # Try to reduce RealSense frame queue delay.
        for sensor in device.query_sensors():
            if sensor.supports(
                rs.option.frames_queue_size
            ):
                try:
                    sensor.set_option(
                        rs.option.frames_queue_size,
                        1,
                    )
                except RuntimeError:
                    pass

    except Exception as error:
        print("[ERROR] Could not start RealSense.")
        print(f"[ERROR] {error}")

        if pipeline_started:
            pipeline.stop()

        return

    align = rs.align(rs.stream.color)
    colorizer = rs.colorizer() if (SHOW_DEPTH and show_window) else None

    # Initialize ROS 2 publisher so topics are active even in direct RealSense mode
    ros_node = None
    ros_img_pub = None
    ros_comp_pub = None
    ros_pos_pub = None
    map_tracker = None
    br = None

    min_ros_interval = 1.0 / max(1.0, float(publish_fps))
    last_ros_pub = 0.0

    try:
        import rclpy
        from sensor_msgs.msg import Image as RosImage, CompressedImage as RosCompressedImage
        from geometry_msgs.msg import PointStamped
        from cv_bridge import CvBridge

        if not rclpy.ok():
            rclpy.init()
        ros_node = rclpy.create_node("realsense_face_publisher")
        map_tracker = PersonMapTracker(
            ros_node, target_frame=target_frame, stop_on_match=stop_on_match
        )
        br = CvBridge()
        ros_img_pub = ros_node.create_publisher(
            RosImage, "camera/face_recognition/image_raw", 1
        )
        ros_comp_pub = ros_node.create_publisher(
            RosCompressedImage, "camera/face_recognition/image_raw/compressed", 1
        )
        ros_pos_pub = ros_node.create_publisher(
            PointStamped, "camera/face_recognition/person_position", 10
        )
        print("[ROS] Node active: 'realsense_face_publisher'")
        print("      Publishing -> /camera/face_recognition/image_raw (lazy: 0 bytes unless subscribed)")
        print("      Publishing -> /camera/face_recognition/image_raw/compressed (~20KB, active)")
        print("      Publishing -> /camera/face_recognition/person_position")
        print(f"      Tracking frame: '{target_frame}' (3D RViz markers & dynamic TF active)")
    except Exception as exc:
        print(f"[ROS] Optional ROS publishing disabled: {exc}")

    match_histories = {}
    cached_annotations = []

    frame_number = 0

    display_fps = 0.0
    inference_fps = 0.0

    display_frame_count = 0
    display_timer = time.perf_counter()

    print("[SYSTEM] RealSense camera running.")
    if show_window:
        print("[SYSTEM] Press 'q' in display window to exit.")
    else:
        print("[SYSTEM] Running in headless mode on Jetson (no GUI window). Press Ctrl+C to exit.")

    try:
        while True:
            try:
                frames = pipeline.wait_for_frames(
                    timeout_ms=5000
                )

                aligned_frames = align.process(frames)

                color_frame = (
                    aligned_frames.get_color_frame()
                )
                depth_frame = (
                    aligned_frames.get_depth_frame()
                )

                if not color_frame or not depth_frame:
                    continue

                depth_image = None
                if SHOW_DEPTH and colorizer is not None and show_window:
                    depth_color_frame = colorizer.colorize(
                        depth_frame
                    )
                    depth_image = np.asanyarray(
                        depth_color_frame.get_data()
                    )

                color_image = np.asanyarray(
                    color_frame.get_data()
                )

                frame_number += 1
                display_frame_count += 1

                if (
                    frame_number == 1
                    or frame_number % PROCESS_EVERY_N_FRAMES == 0
                ):
                    inference_start = time.perf_counter()

                    cached_annotations = recognize_faces(
                        frame=color_image,
                        face_app=face_app,
                        reference_encodings=reference_encodings,
                        match_histories=match_histories,
                        depth_frame=depth_frame,
                        rs_module=rs,
                    )

                    inference_time = (
                        time.perf_counter()
                        - inference_start
                    )

                    if inference_time >= 0.002:
                        inference_fps = 1.0 / inference_time
                    else:
                        inference_fps = 0.0

                    # In headless mode on Jetson, print detected faces with 3D coordinates
                    if not show_window and cached_annotations:
                        for ann in cached_annotations:
                            pos = ann.get("position_3d")
                            if pos:
                                print(
                                    f"[FACE] {ann['lines'][0]} | "
                                    f"3D: X={pos['x']:+.2f}m, Y={pos['y']:+.2f}m, Z={pos['z']:.2f}m "
                                    f"(Dist: {pos['distance']:.2f}m)"
                                )
                            else:
                                print(f"[FACE] {ann['lines'][0]}")

                current_time = time.perf_counter()
                display_elapsed = current_time - display_timer

                if display_elapsed >= 1.0:
                    display_fps = (
                        display_frame_count / display_elapsed
                    )

                    display_frame_count = 0
                    display_timer = current_time

                    if not show_window and not cached_annotations and frame_number % 30 == 0:
                        print(
                            f"[STATUS] RealSense active | FPS: {display_fps:.1f} | Tracking..."
                        )

                # Publish to ROS 2 if available and throttled to publish_fps
                if ros_node is not None:
                    now_ros = time.perf_counter()
                    if (now_ros - last_ros_pub) >= min_ros_interval:
                        last_ros_pub = now_ros

                        ros_annotated_frame = draw_annotations(
                            color_image,
                            cached_annotations,
                        )
                        draw_system_information(
                            ros_annotated_frame,
                            display_fps,
                            inference_fps,
                        )
                        now_msg = ros_node.get_clock().now().to_msg()
                        try:
                            # 1. Lazy publishing for raw 1MB image:
                            # ONLY serialize and publish if someone explicitly subscribes to raw topic.
                            # When viewing compressed in RViz, subscription_count is 0 -> 0 raw MB sent!
                            if ros_img_pub is not None and ros_img_pub.get_subscription_count() > 0:
                                out_msg = br.cv2_to_imgmsg(ros_annotated_frame, encoding="bgr8")
                                out_msg.header.stamp = now_msg
                                out_msg.header.frame_id = "camera_color_optical_frame"
                                ros_img_pub.publish(out_msg)

                            # 2. Compressed JPEG (~20KB, <1 Mbps):
                            # Always publish at the throttled rate so RViz and rqt discover and display it immediately.
                            succ, enc_frame = cv2.imencode('.jpg', ros_annotated_frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
                            if succ:
                                comp_out = RosCompressedImage()
                                comp_out.header.stamp = now_msg
                                comp_out.header.frame_id = "camera_color_optical_frame"
                                comp_out.format = 'jpeg'
                                comp_out.data = enc_frame.tobytes()
                                ros_comp_pub.publish(comp_out)
                        except Exception as pub_err:
                            print(f"[ROS] Publishing error: {pub_err}")

                        if cached_annotations:
                            if map_tracker is not None:
                                map_tracker.process_annotations(cached_annotations, now_msg)
                            for ann in cached_annotations:
                                pos = ann.get("position_3d")
                                if pos:
                                    pt_msg = PointStamped()
                                    pt_msg.header.stamp = now_msg
                                    pt_msg.header.frame_id = "camera_color_optical_frame"
                                    pt_msg.point.x = float(pos["x"])
                                    pt_msg.point.y = float(pos["y"])
                                    pt_msg.point.z = float(pos["z"])
                                    ros_pos_pub.publish(pt_msg)
                                    break
                    rclpy.spin_once(ros_node, timeout_sec=0.0)

                if show_window:
                    result_frame = draw_annotations(
                        color_image,
                        cached_annotations,
                    )

                    if not reference_encodings:
                        cv2.putText(
                            result_frame,
                            "No reference images loaded",
                            (10, 80),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.7,
                            (0, 165, 255),
                            2,
                            cv2.LINE_AA,
                        )

                    draw_system_information(
                        result_frame,
                        display_fps,
                        inference_fps,
                    )

                    try:
                        cv2.imshow(
                            "RealSense Color - Face Recognition",
                            result_frame,
                        )

                        if SHOW_DEPTH and depth_image is not None:
                            cv2.imshow(
                                "RealSense Depth",
                                depth_image,
                            )

                        key = cv2.waitKey(1) & 0xFF

                        if key == ord("q"):
                            break
                    except Exception:
                        pass
                else:
                    time.sleep(0.001)

            except RuntimeError as error:
                print(f"[WARN] RealSense runtime error: {error}")
                continue
            except Exception as error:
                print(f"[ERROR] Unexpected RealSense failure: {error}")
                break

    except KeyboardInterrupt:
        print("\n[SYSTEM] Keyboard interruption received.")

    finally:
        print("[CAMERA] Stopping RealSense...")

        if pipeline_started:
            pipeline.stop()

        if ros_node is not None:
            try:
                ros_node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass

        if show_window:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        print("[SYSTEM] RealSense camera closed.")


# ================================================================
# ROS 2 subscriber / publisher node
# ================================================================

def run_ros_camera(
    face_app,
    reference_encodings,
    show_window=False,
    publish_fps=5.0,
    enable_raw=False,
    target_frame="map",
    stop_on_match=False,
):
    """
    Subscribes to the ROS 2 topics published by video_stream.py,
    runs InsightFace recognition on every incoming color frame, and
    republishes the annotated result on camera/face_recognition/image_raw.

    Topic graph
    -----------
    Subscribed:
        camera/color/image_raw          (sensor_msgs/Image, bgr8)
        camera/depth/image_rect_raw     (sensor_msgs/Image, 16UC1)
    Published:
        camera/face_recognition/image_raw  (sensor_msgs/Image, bgr8)
    """

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import (
            QoSProfile,
            QoSReliabilityPolicy,
            QoSHistoryPolicy,
        )
        from sensor_msgs.msg import Image, CompressedImage
        from geometry_msgs.msg import PointStamped
        from cv_bridge import CvBridge
    except ImportError as exc:
        print(f"[ERROR] ROS 2 import failed: {exc}")
        print("[INFO] Make sure ROS 2 is sourced and rclpy / cv_bridge are installed.")
        return

    # Best-effort QoS for incoming camera streams from video_stream.py
    SUB_QOS = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
    )

    # RELIABLE QoS for outgoing publishers so standard ROS 2 tools
    # (rqt_image_view, ros2 topic echo, RViz2) receive frames without
    # needing to manually match BEST_EFFORT on the viewer side.
    PUB_QOS = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
    )

    class FaceRecognitionNode(Node):
        def __init__(self):
            super().__init__("face_recognition_node")

            self._show_window = show_window
            self._br = CvBridge()
            self._face_app = face_app
            self._reference_encodings = reference_encodings
            self._match_histories = {}
            self._cached_annotations = []
            self._frame_number = 0
            self._enable_raw = enable_raw
            self._target_frame = target_frame
            self._stop_on_match = stop_on_match
            self._map_tracker = PersonMapTracker(
                self, target_frame=target_frame, stop_on_match=stop_on_match
            )

            # Hotspot bandwidth protection: throttle outgoing ROS frame rate
            self._publish_fps = max(1.0, float(publish_fps))
            self._min_pub_interval = 1.0 / self._publish_fps
            self._last_pub_time = 0.0

            self._display_fps = 0.0
            self._inference_fps = 0.0
            self._display_frame_count = 0
            self._display_timer = time.perf_counter()

            # Latest depth image received (numpy uint16 array or None).
            # Written from the depth callback, read from the color callback.
            # Both run on the same executor thread, so no lock is needed.
            self._latest_depth_image = None

            self._color_sub = self.create_subscription(
                Image,
                "camera/color/image_raw",
                self._color_callback,
                SUB_QOS,
            )

            self._depth_sub = self.create_subscription(
                Image,
                "camera/depth/image_rect_raw",
                self._depth_callback,
                SUB_QOS,
            )

            self._result_pub = self.create_publisher(
                Image,
                "camera/face_recognition/image_raw",
                PUB_QOS,
            )

            self._result_comp_pub = self.create_publisher(
                CompressedImage,
                "camera/face_recognition/image_raw/compressed",
                PUB_QOS,
            )

            self._position_pub = self.create_publisher(
                PointStamped,
                "camera/face_recognition/person_position",
                PUB_QOS,
            )

            self.get_logger().info(
                "[FACE] Subscribed to camera/color/image_raw "
                "and camera/depth/image_rect_raw."
            )
            pub_info = "camera/face_recognition/image_raw/compressed (~25KB, hotspot-safe)"
            if self._enable_raw:
                pub_info += " and camera/face_recognition/image_raw (raw 1MB)"
            self.get_logger().info(f"[FACE] Publishing on {pub_info} and person_position.")
            if self._show_window:
                self.get_logger().info("[FACE] Display window enabled. Press 'q' in the window to exit.")

        # ------------------------------------------------------------------
        # Depth callback — caches the latest depth array for use in the
        # color callback to calculate 3D face position.
        # ------------------------------------------------------------------
        def _depth_callback(self, msg: "Image"):
            try:
                self._latest_depth_image = self._br.imgmsg_to_cv2(
                    msg, desired_encoding="passthrough"
                )
            except Exception as exc:
                self.get_logger().warn(f"[FACE] Depth conversion failed: {exc}")

        # ------------------------------------------------------------------
        # Color callback — main processing path.
        # ------------------------------------------------------------------
        def _color_callback(self, msg: "Image"):
            try:
                color_image = self._br.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            except Exception as exc:
                self.get_logger().warn(f"[FACE] Color conversion failed: {exc}")
                return

            self._frame_number += 1
            self._display_frame_count += 1

            if (
                self._frame_number == 1
                or self._frame_number % PROCESS_EVERY_N_FRAMES == 0
            ):
                inference_start = time.perf_counter()

                # Pass the latest aligned depth image so 3D coordinates (x, y, z)
                # and distance (m) are computed using calibrated camera optics.
                self._cached_annotations = recognize_faces(
                    frame=color_image,
                    face_app=self._face_app,
                    reference_encodings=self._reference_encodings,
                    match_histories=self._match_histories,
                    depth_frame=self._latest_depth_image,
                    rs_module=None,
                )

                inference_time = time.perf_counter() - inference_start
                if inference_time >= 0.002:
                    self._inference_fps = 1.0 / inference_time
                else:
                    self._inference_fps = 0.0

                # In headless mode on Jetson, always print detected faces
                # (including Unknown) with similarity scores so threshold can be tuned.
                if not self._show_window:
                    if self._cached_annotations:
                        for ann in self._cached_annotations:
                            pos = ann.get("position_3d")
                            if pos:
                                print(
                                    f"[FACE] {ann['lines'][0]} | "
                                    f"3D: X={pos['x']:+.2f}m, Y={pos['y']:+.2f}m, Z={pos['z']:.2f}m "
                                    f"(Dist: {pos['distance']:.2f}m)"
                                )
                            else:
                                print(f"[FACE] {ann['lines'][0]}")
                    else:
                        # No face detected — print periodically to confirm pipeline is alive
                        if self._frame_number % 30 == 0:
                            print(f"[FACE] No faces detected (frame {self._frame_number})")

            # Update display FPS once per second.
            current_time = time.perf_counter()
            display_elapsed = current_time - self._display_timer
            if display_elapsed >= 1.0:
                self._display_fps = (
                    self._display_frame_count / display_elapsed
                )
                self._display_frame_count = 0
                self._display_timer = current_time

            result_frame = draw_annotations(color_image, self._cached_annotations)

            if not self._reference_encodings:
                cv2.putText(
                    result_frame,
                    "No reference images loaded",
                    (10, 80),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 165, 255),
                    2,
                    cv2.LINE_AA,
                )

            draw_system_information(
                result_frame,
                self._display_fps,
                self._inference_fps,
            )

            # Optional local display window
            if self._show_window:
                cv2.imshow("ROS - Face Recognition", result_frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    rclpy.shutdown()

            # Throttle publishing over ROS network to protect WiFi hotspot bandwidth
            now_t = time.perf_counter()
            if (now_t - self._last_pub_time) >= self._min_pub_interval:
                self._last_pub_time = now_t
                try:
                    # 1. Raw image (~1MB): Lazy publishing (only send if a viewer explicitly subscribes to raw)
                    if self._result_pub is not None and self._result_pub.get_subscription_count() > 0:
                        out_msg = self._br.cv2_to_imgmsg(result_frame, encoding="bgr8")
                        out_msg.header = msg.header
                        self._result_pub.publish(out_msg)

                    # 2. Compressed JPEG (~20KB, <1 Mbps): Always publish at throttled rate for RViz / rqt
                    succ, enc_res = cv2.imencode('.jpg', result_frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
                    if succ:
                        comp_msg = CompressedImage()
                        comp_msg.header = msg.header
                        comp_msg.format = 'jpeg'
                        comp_msg.data = enc_res.tobytes()
                        self._result_comp_pub.publish(comp_msg)
                except Exception as exc:
                    if rclpy.ok():
                        self.get_logger().warn(
                            f"[FACE] Publish failed: {exc}"
                        )

            # Publish 3D person position on ROS topic and map TF / markers
            if self._cached_annotations:
                if self._map_tracker is not None:
                    self._map_tracker.process_annotations(self._cached_annotations, msg.header.stamp)
                for ann in self._cached_annotations:
                    pos = ann.get("position_3d")
                    if pos:
                        try:
                            pt_msg = PointStamped()
                            pt_msg.header = msg.header
                            pt_msg.header.frame_id = "camera_color_optical_frame"
                            pt_msg.point.x = float(pos["x"])
                            pt_msg.point.y = float(pos["y"])
                            pt_msg.point.z = float(pos["z"])
                            self._position_pub.publish(pt_msg)
                        except Exception:
                            pass
                        break

    rclpy.init()
    node = FaceRecognitionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n[SYSTEM] Keyboard interruption received.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if show_window:
            cv2.destroyAllWindows()
        print("[SYSTEM] ROS face recognition node shut down.")


# ================================================================
# Command-line arguments
# ================================================================

def parse_arguments():
    parser = argparse.ArgumentParser(
        description=(
            "Optimized InsightFace recognition using a laptop "
            "webcam, Intel RealSense D435i, or ROS 2 camera topics."
        )
    )

    parser.add_argument(
        "--source",
        choices=["laptop", "realsense", "ros"],
        default="laptop",
        help=(
            "Select image source: "
            "'laptop' = local webcam, "
            "'realsense' = direct RealSense pipeline, "
            "'ros' = subscribe to ROS 2 camera topics from video_stream.py."
        ),
    )

    parser.add_argument(
        "--camera-index",
        type=int,
        default=LAPTOP_CAMERA_INDEX,
        help="OpenCV laptop camera index.",
    )

    parser.add_argument(
        "--reference-folder",
        type=str,
        default=REFERENCE_IMAGE_FOLDER,
        help="Folder containing reference face images.",
    )

    parser.add_argument(
        "--list-realsense-modes",
        action="store_true",
        help="Print supported RealSense resolutions/FPS and exit.",
    )

    parser.add_argument(
        "--show-window",
        action="store_true",
        default=False,
        help="Open an OpenCV display window (disabled by default on headless Jetson / SSH).",
    )

    parser.add_argument(
        "--device",
        choices=["auto", "gpu", "cpu"],
        default="auto",
        help="Target hardware device: 'auto' (default, use GPU if available), 'gpu', or 'cpu'.",
    )

    parser.add_argument(
        "--process-every-n-frames",
        type=int,
        default=PROCESS_EVERY_N_FRAMES,
        help=f"Run face inference every N frames (default: {PROCESS_EVERY_N_FRAMES}). Higher values (6, 8, 10) save power and keep the Jetson cooler.",
    )

    parser.add_argument(
        "--publish-fps",
        type=float,
        default=5.0,
        help="Rate (in FPS / Hz) to publish annotated video to ROS topics (default: 5.0). Keeps bandwidth under 1 Mbps on mobile hotspots.",
    )

    parser.add_argument(
        "--enable-raw",
        action="store_true",
        default=False,
        help="Enable publishing uncompressed 1MB raw image topic in addition to compressed JPEG (disabled by default to protect WiFi hotspots).",
    )

    parser.add_argument(
        "--target-frame",
        type=str,
        default="map",
        help="Target coordinate frame for person localization (default: 'map', fallback: 'odom' or 'base_link').",
    )

    parser.add_argument(
        "--threshold",
        type=float,
        default=MATCH_THRESHOLD,
        help=f"Cosine similarity threshold for face match (default: {MATCH_THRESHOLD}).",
    )

    parser.add_argument(
        "--person-name",
        type=str,
        default=PERSON_NAME,
        help=f"Name to assign to matching person (default: '{PERSON_NAME}').",
    )

    parser.add_argument(
        "--stop-on-match",
        action="store_true",
        default=False,
        help="Halt robot exploration (pause explore_node and publish zero /cmd_vel) when the target person is detected.",
    )

    return parser.parse_args()


# ================================================================
# Main
# ================================================================

def main():
    args = parse_arguments()

    global PROCESS_EVERY_N_FRAMES, MATCH_THRESHOLD, PERSON_NAME
    if args.process_every_n_frames and args.process_every_n_frames > 0:
        PROCESS_EVERY_N_FRAMES = args.process_every_n_frames
    if args.threshold and args.threshold > 0:
        MATCH_THRESHOLD = float(args.threshold)
    if args.person_name:
        PERSON_NAME = args.person_name

    print("=" * 60)
    print("Optimized InsightFace Recognition & Search")
    print(f"Target Person: '{PERSON_NAME}' | Threshold: {MATCH_THRESHOLD:.2f}")
    print(f"Target Frame: '{args.target_frame}' | Stop on match: {args.stop_on_match}")
    print(f"Power setting: Inference every {PROCESS_EVERY_N_FRAMES} frames (~{30 // max(1, PROCESS_EVERY_N_FRAMES)} FPS inference)")
    print(f"Network setting: Publishing to ROS at {args.publish_fps:.1f} FPS (bandwidth-friendly)")
    print("=" * 60)

    if args.list_realsense_modes:
        list_realsense_supported_modes()
        return
    

    try:
        face_app = create_face_analyzer(device=args.device)
    except Exception as error:
        print(
            f"[FATAL] InsightFace initialization failed: "
            f"{error}"
        )
        return

    reference_encodings = load_reference_encodings(
        folder_path=args.reference_folder,
        face_app=face_app,
    )

    if args.source == "laptop":
        run_laptop_camera(
            face_app=face_app,
            reference_encodings=reference_encodings,
            camera_index=args.camera_index,
            show_window=args.show_window,
        )

    elif args.source == "realsense":
        run_realsense_camera(
            face_app=face_app,
            reference_encodings=reference_encodings,
            show_window=args.show_window,
            publish_fps=args.publish_fps,
            enable_raw=args.enable_raw,
            target_frame=args.target_frame,
            stop_on_match=args.stop_on_match,
        )

    elif args.source == "ros":
        run_ros_camera(
            face_app=face_app,
            reference_encodings=reference_encodings,
            show_window=args.show_window,
            publish_fps=args.publish_fps,
            enable_raw=args.enable_raw,
            target_frame=args.target_frame,
            stop_on_match=args.stop_on_match,
        )


if __name__ == "__main__":
    main()
