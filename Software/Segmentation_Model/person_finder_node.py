#!/usr/bin/env python3
"""
Person Finder & Map Localization Node
======================================
Autonomous Person Search & 3D Map Localization using InsightFace, RealSense Depth,
Nav2, and SLAM Toolbox.

Core Capabilities:
1. Explores the map while searching for reference people in reference_faces/.
2. Computes the real-world 3D position (X, Y, Z) in the 'map' coordinate frame using TF2.
3. Broadcasts dynamic TF: map -> person_<name> (visualized in RViz).
4. Publishes 3D RViz markers:
   - Green 3D cylinder marking physical person position on map.
   - View-facing floating 3D text showing name and similarity score.
5. Publishes /camera/face_recognition/person_map_pose (PointStamped).
6. Bandwidth-safe: Publishes lightweight compressed JPEG (~20KB @ 5 FPS) to protect WiFi hotspot.
7. Optional --stop-on-match: Pauses frontier exploration (/explore/resume = False)
   and stops robot (/cmd_vel = 0) upon discovering the target person.
"""

import os
import sys
import time
import argparse
from collections import deque

import cv2
import numpy as np

# ROS 2 imports
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    import tf2_ros
    import tf2_geometry_msgs
    from geometry_msgs.msg import PointStamped, TransformStamped, Twist
    from std_msgs.msg import Bool
    from sensor_msgs.msg import Image, CompressedImage
    from visualization_msgs.msg import Marker, MarkerArray
    from cv_bridge import CvBridge
except ImportError as exc:
    print(f"[FATAL] ROS 2 imports failed: {exc}")
    print("[INFO] Please source ROS 2 Humble before running:")
    print("       source /opt/ros/humble/setup.bash")
    sys.exit(1)


# ================================================================
# Configuration Defaults
# ================================================================
DEFAULT_REF_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reference_faces")
DEFAULT_TARGET_FRAME = "map"
DEFAULT_CAMERA_FRAME = "camera_color_optical_frame"
DEFAULT_THRESHOLD = 0.40
DEFAULT_PUB_FPS = 5.0
DEFAULT_PROCESS_EVERY_N = 6
DEFAULT_TARGET_NAME = "Target"

# RealSense default profile
REALSENSE_WIDTH = 640
REALSENSE_HEIGHT = 480
REALSENSE_FPS = 30


# ================================================================
# InsightFace Embedding Helper
# ================================================================
def normalize_embedding(emb: np.ndarray) -> np.ndarray:
    norm = np.linalg.norm(emb)
    return emb / norm if norm > 1e-6 else emb


def cosine_similarity(emb1: np.ndarray, emb2: np.ndarray) -> float:
    return float(np.dot(emb1, emb2))


class FaceMatcher:
    """Manages InsightFace inference and reference face matching on Jetson GPU."""

    def __init__(self, ref_dir=DEFAULT_REF_DIR, device="gpu", threshold=DEFAULT_THRESHOLD, target_name=DEFAULT_TARGET_NAME):
        self.ref_dir = ref_dir
        self.threshold = threshold
        self.target_name = target_name
        self.match_histories = {}
        self.reference_embeddings = []

        import insightface
        from insightface.app import FaceAnalysis

        providers = ["CUDAExecutionProvider", "CPUExecutionProvider"] if device in ("gpu", "auto") else ["CPUExecutionProvider"]
        ctx_id = 0 if device in ("gpu", "auto") else -1

        print(f"[MODEL] Loading InsightFace (providers={providers}, ctx_id={ctx_id})...")
        self.app = FaceAnalysis(
            name="buffalo_s",
            root="~/.insightface",
            allowed_modules=["detection", "recognition"],
            providers=providers,
        )
        self.app.prepare(ctx_id=ctx_id, det_size=(320, 320))
        print("[MODEL] InsightFace initialized successfully on GPU.")

        self.load_reference_faces()

    def load_reference_faces(self):
        self.reference_embeddings = []
        if not os.path.isdir(self.ref_dir):
            print(f"[WARN] Reference directory '{self.ref_dir}' does not exist.")
            return

        supported_ext = (".jpg", ".jpeg", ".png", ".bmp", ".webp")
        for fn in sorted(os.listdir(self.ref_dir)):
            if not fn.lower().endswith(supported_ext):
                continue
            path = os.path.join(self.ref_dir, fn)
            img = cv2.imread(path)
            if img is None:
                continue
            try:
                faces = self.app.get(img)
            except Exception as e:
                print(f"[WARN] Failed to process reference image '{fn}': {e}")
                continue

            if not faces:
                print(f"[WARN] No face found in reference '{fn}'")
                continue

            faces.sort(key=lambda f: (f.bbox[2] - f.bbox[0]) * (f.bbox[3] - f.bbox[1]), reverse=True)
            norm_emb = normalize_embedding(faces[0].normed_embedding)
            self.reference_embeddings.append((fn, norm_emb))
            print(f"[REF] Loaded reference face from '{fn}'")

        print(f"[REF] Total reference targets loaded: {len(self.reference_embeddings)}")

    def match_frame(self, bgr_image, depth_frame=None, rs_module=None):
        """
        Runs face detection and ArcFace comparison.
        Returns list of detection dictionaries with 3D camera coordinates.
        """
        h, w = bgr_image.shape[:2]
        small_img = cv2.resize(bgr_image, (0, 0), fx=0.5, fy=0.5)

        try:
            faces = self.app.get(small_img)
        except Exception as e:
            return []

        results = []
        for face in faces:
            # Scale bbox back to original 640x480 resolution
            bbox = [int(v * 2.0) for v in face.bbox]
            l, t, r, b = max(0, bbox[0]), max(0, bbox[1]), min(w - 1, bbox[2]), min(h - 1, bbox[3])

            emb = normalize_embedding(face.normed_embedding)
            best_sim = 0.0
            matched_ref = None

            for ref_name, ref_emb in self.reference_embeddings:
                sim = cosine_similarity(emb, ref_emb)
                if sim > best_sim:
                    best_sim = sim
                    matched_ref = ref_name

            is_match = (best_sim >= self.threshold) and (len(self.reference_embeddings) > 0)
            person_label = self.target_name if is_match else "Unknown"

            # 3D Position Extraction
            pos_3d = self._extract_3d(depth_frame, l, t, r, b, w, h, rs_module)

            results.append({
                "bbox": (l, t, r, b),
                "is_match": is_match,
                "name": person_label,
                "similarity": best_sim,
                "position_3d": pos_3d,
            })

        return results

    def _extract_3d(self, depth_frame, l, t, r, b, w, h, rs_module):
        if depth_frame is None:
            return None

        cx = (l + r) // 2
        cy = (t + b) // 2

        # Extract depth sample around face center
        depth_m = None
        if hasattr(depth_frame, "get_distance"):
            # pyrealsense2 depth frame object
            d = depth_frame.get_distance(cx, cy)
            if d > 0.15 and d < 8.0:
                depth_m = float(d)
        elif isinstance(depth_frame, np.ndarray):
            # 16-bit millimeter depth image
            patch = depth_frame[max(0, cy - 8):min(h, cy + 9), max(0, cx - 8):min(w, cx + 9)]
            valid = patch[patch > 150]
            if len(valid) > 0:
                depth_m = float(np.median(valid)) / 1000.0

        if depth_m is None or depth_m <= 0.15:
            return None

        # Camera Intrinsic Deprojection (RealSense D435i optical baseline: 640x480)
        fx = 604.609 * (w / 640.0)
        fy = 604.523 * (h / 480.0)
        c_x = 327.637 * (w / 640.0)
        c_y = 244.241 * (h / 480.0)

        x_cam = float((cx - c_x) * depth_m / fx)
        y_cam = float((cy - c_y) * depth_m / fy)
        z_cam = float(depth_m)
        dist = float(np.sqrt(x_cam**2 + y_cam**2 + z_cam**2))

        return {"x": x_cam, "y": y_cam, "z": z_cam, "distance": dist}


# ================================================================
# Person Map Tracker (TF & 3D Markers)
# ================================================================
class PersonMapTracker:
    """Transforms 3D face coordinates to map frame, broadcasts TF, and creates RViz markers."""

    def __init__(self, node: Node, target_frame=DEFAULT_TARGET_FRAME, stop_on_match=False):
        self.node = node
        self.target_frame = target_frame
        self.stop_on_match = stop_on_match
        self.last_stop_cmd_t = 0.0
        self.match_count = 0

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
        self.target_found_pub = self.node.create_publisher(
            Bool, "camera/face_recognition/target_found", 10
        )
        self.static_tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self.node)

    def process(self, detections, stamp, camera_frame=DEFAULT_CAMERA_FRAME):
        if not detections:
            return

        marker_array = MarkerArray()
        timeout = rclpy.duration.Duration(seconds=0.08)

        for idx, det in enumerate(detections):
            pos_3d = det.get("position_3d")
            if not pos_3d:
                continue

            is_match = det.get("is_match", False)
            # Only publish transforms and markers for the matched target person (ignore unknown)
            if not is_match:
                continue

            pt_cam = PointStamped()
            # Use Time 0 (latest transform) to avoid extrapolation errors
            pt_cam.header.stamp = rclpy.time.Time().to_msg()
            pt_cam.header.frame_id = camera_frame
            pt_cam.point.x = float(pos_3d["x"])
            pt_cam.point.y = float(pos_3d["y"])
            pt_cam.point.z = float(pos_3d["z"])

            pt_target = None
            resolved_frame = None

            for frame in (self.target_frame, "odom", "base_link"):
                try:
                    if self.tf_buffer.can_transform(frame, camera_frame, rclpy.time.Time(), timeout=timeout):
                        pt_target = self.tf_buffer.transform(pt_cam, frame, timeout=timeout)
                        resolved_frame = frame
                        break
                except Exception:
                    continue

            if pt_target is None:
                continue

            name = det.get("name", "Target")
            sim = det.get("similarity", 0.0)

            # 1. Publish PointStamped in map frame
            pt_target.header.stamp = stamp
            self.map_pose_pub.publish(pt_target)

            # 2. Dynamic TF: map -> person_<name>
            tf_child = f"person_{name.lower().replace(' ', '_')}"
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = resolved_frame
            t.child_frame_id = tf_child
            t.transform.translation.x = float(pt_target.point.x)
            t.transform.translation.y = float(pt_target.point.y)
            t.transform.translation.z = float(pt_target.point.z)
            t.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(t)

            # 3. Permanent Static TF: map -> target_final_pos (locked final position on map)
            static_t = TransformStamped()
            static_t.header.stamp = stamp
            static_t.header.frame_id = resolved_frame
            static_t.child_frame_id = f"target_{name.lower().replace(' ', '_')}_final"
            static_t.transform.translation.x = float(pt_target.point.x)
            static_t.transform.translation.y = float(pt_target.point.y)
            static_t.transform.translation.z = float(pt_target.point.z)
            static_t.transform.rotation.w = 1.0
            self.static_tf_broadcaster.sendTransform(static_t)

            self.target_found_pub.publish(Bool(data=True))
            self.match_count += 1
            if self.match_count % 3 == 1:
                print(
                    f"\n=======================================================\n"
                    f">>> [TARGET PERSON FOUND] '{name}' (Similarity: {sim:.2f}) <<<\n"
                    f"    Map Location: X={pt_target.point.x:+.2f}m, Y={pt_target.point.y:+.2f}m, Z={pt_target.point.z:+.2f}m\n"
                    f"    Dynamic TF: '{tf_child}' pinned on '{resolved_frame}'\n"
                    f"    Permanent Static TF: '{static_t.child_frame_id}' latched on '{resolved_frame}'\n"
                    f"=======================================================\n"
                )

            if self.stop_on_match:
                now_t = time.perf_counter()
                if now_t - self.last_stop_cmd_t > 0.5:
                    self.last_stop_cmd_t = now_t
                    pause_msg = Bool()
                    pause_msg.data = False
                    self.explore_resume_pub.publish(pause_msg)
                    stop_twist = Twist()
                    self.cmd_vel_pub.publish(stop_twist)
                    print("[ACTION] Target found! Paused exploration and halted robot.")

            # 4. Permanent 3D Cylinder Marker for RViz Map (lifetime = 0 is permanent)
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
            marker_array.markers.append(cyl)

            # 5. Permanent View-facing floating 3D text label above the cylinder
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
            txt.text = f"[TARGET LOCKED] {name} ({sim:.2f})"
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = 0.1, 1.0, 0.1, 1.0
            txt.lifetime = rclpy.duration.Duration(seconds=0).to_msg()
            marker_array.markers.append(txt)

        if marker_array.markers:
            self.marker_pub.publish(marker_array)


# ================================================================
# ROS 2 Dedicated Person Finder Node
# ================================================================
class PersonFinderNode(Node):
    """
    Subscribes to ROS camera topics or interfaces directly with RealSense,
    detects faces against reference_faces/, localizes people in map, and publishes RViz markers.
    """

    def __init__(self, args):
        super().__init__("person_finder_node")
        self.args = args
        self.br = CvBridge()

        # Initialize face matcher
        self.matcher = FaceMatcher(
            ref_dir=args.reference_folder,
            device=args.device,
            threshold=args.threshold,
            target_name=args.person_name,
        )

        # Initialize Map & TF Tracker
        self.tracker = PersonMapTracker(
            self,
            target_frame=args.target_frame,
            stop_on_match=args.stop_on_match,
        )

        # Bandwidth throttling parameters
        self.min_pub_interval = 1.0 / max(1.0, float(args.publish_fps))
        self.last_pub_t = 0.0
        self.frame_count = 0
        self.cached_detections = []

        # Outgoing publishers (Reliable QoS for RViz)
        pub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.img_raw_pub = self.create_publisher(
            Image, "camera/face_recognition/image_raw", pub_qos
        )
        self.img_comp_pub = self.create_publisher(
            CompressedImage, "camera/face_recognition/image_raw/compressed", pub_qos
        )
        self.pos_pub = self.create_publisher(
            PointStamped, "camera/face_recognition/person_position", pub_qos
        )

        # Topic subscriptions
        sub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.latest_depth_img = None
        self.create_subscription(
            Image, "camera/depth/image_rect_raw", self._depth_cb, sub_qos
        )
        self.create_subscription(
            Image, "camera/color/image_raw", self._color_cb, sub_qos
        )

        self.get_logger().info("======================================================")
        self.get_logger().info(" PersonFinderNode Active")
        self.get_logger().info(f" Target Person: '{args.person_name}' | Threshold: {args.threshold:.2f}")
        self.get_logger().info(f" Target Frame: '{args.target_frame}' | Stop on Match: {args.stop_on_match}")
        self.get_logger().info(f" Publishing compressed video at {args.publish_fps} FPS to RViz")
        self.get_logger().info("======================================================")

    def _depth_cb(self, msg: Image):
        try:
            self.latest_depth_img = self.br.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception:
            pass

    def _color_cb(self, msg: Image):
        try:
            color_img = self.br.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return

        self.frame_count += 1
        # Inference pacing to save GPU power
        if self.frame_count == 1 or (self.frame_count % self.args.process_every_n_frames == 0):
            self.cached_detections = self.matcher.match_frame(
                color_img, depth_frame=self.latest_depth_img
            )

        # Process TF and RViz 3D markers
        if self.cached_detections:
            self.tracker.process(self.cached_detections, msg.header.stamp)

        # Publish throttled video to ROS (Bandwidth protection)
        now_t = time.perf_counter()
        if (now_t - self.last_pub_t) >= self.min_pub_interval:
            self.last_pub_t = now_t
            annotated = self._draw(color_img, self.cached_detections)

            # 1. Raw image: Lazy publishing (0 bytes if not subscribed)
            if self.args.enable_raw and self.img_raw_pub.get_subscription_count() > 0:
                raw_out = self.br.cv2_to_imgmsg(annotated, encoding="bgr8")
                raw_out.header = msg.header
                self.img_raw_pub.publish(raw_out)

            # 2. Compressed JPEG (~20KB, <1 Mbps)
            succ, enc = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 60])
            if succ:
                comp_out = CompressedImage()
                comp_out.header = msg.header
                comp_out.format = "jpeg"
                comp_out.data = enc.tobytes()
                self.img_comp_pub.publish(comp_out)

            # 3. Publish single 3D position
            for det in self.cached_detections:
                pos = det.get("position_3d")
                if pos:
                    p = PointStamped()
                    p.header = msg.header
                    p.header.frame_id = DEFAULT_CAMERA_FRAME
                    p.point.x, p.point.y, p.point.z = float(pos["x"]), float(pos["y"]), float(pos["z"])
                    self.pos_pub.publish(p)
                    break

    def _draw(self, img, detections):
        out = img.copy()
        for det in detections:
            l, t, r, b = det["bbox"]
            is_match = det["is_match"]
            name = det["name"]
            sim = det["similarity"]
            pos = det.get("position_3d")

            color = (0, 255, 0) if is_match else (0, 165, 255)
            cv2.rectangle(out, (l, t), (r, b), color, 2)

            label = f"{name} ({sim:.2f})"
            if pos:
                label += f" | {pos['distance']:.2f}m"

            cv2.putText(out, label, (l, max(20, t - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        return out


# ================================================================
# Direct RealSense Pipeline Mode
# ================================================================
def run_direct_realsense(args):
    """Runs PersonFinder directly against RealSense hardware bypassing ROS camera DDS."""
    import pyrealsense2 as rs

    print("[CAMERA] Starting RealSense D435i pipeline directly...")
    pipeline = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, REALSENSE_WIDTH, REALSENSE_HEIGHT, rs.format.bgr8, REALSENSE_FPS)
    cfg.enable_stream(rs.stream.depth, REALSENSE_WIDTH, REALSENSE_HEIGHT, rs.format.z16, REALSENSE_FPS)

    profile = pipeline.start(cfg)
    align = rs.align(rs.stream.color)

    # Initialize ROS node for publishing markers and TF
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("person_finder_node")
    matcher = FaceMatcher(
        ref_dir=args.reference_folder,
        device=args.device,
        threshold=args.threshold,
        target_name=args.person_name,
    )
    tracker = PersonMapTracker(
        node,
        target_frame=args.target_frame,
        stop_on_match=args.stop_on_match,
    )
    br = CvBridge()

    pub_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
    )
    img_raw_pub = node.create_publisher(Image, "camera/face_recognition/image_raw", pub_qos)
    img_comp_pub = node.create_publisher(CompressedImage, "camera/face_recognition/image_raw/compressed", pub_qos)
    pos_pub = node.create_publisher(PointStamped, "camera/face_recognition/person_position", pub_qos)

    min_interval = 1.0 / max(1.0, float(args.publish_fps))
    last_pub = 0.0
    frame_idx = 0
    cached_dets = []

    print("[SYSTEM] RealSense Person Finder active. Press Ctrl+C to terminate.")

    try:
        while rclpy.ok():
            frames = pipeline.wait_for_frames(timeout_ms=5000)
            aligned = align.process(frames)
            c_frame = aligned.get_color_frame()
            d_frame = aligned.get_depth_frame()
            if not c_frame or not d_frame:
                continue

            color_img = np.asanyarray(c_frame.get_data())
            frame_idx += 1

            if frame_idx == 1 or (frame_idx % args.process_every_n_frames == 0):
                cached_dets = matcher.match_frame(color_img, depth_frame=d_frame, rs_module=rs)

            now_msg = node.get_clock().now().to_msg()
            if cached_dets:
                tracker.process(cached_dets, now_msg)

            now_t = time.perf_counter()
            if (now_t - last_pub) >= min_interval:
                last_pub = now_t
                annotated = color_img.copy()
                for det in cached_dets:
                    l, t, r, b = det["bbox"]
                    col = (0, 255, 0) if det["is_match"] else (0, 165, 255)
                    cv2.rectangle(annotated, (l, t), (r, b), col, 2)
                    lbl = f"{det['name']} ({det['similarity']:.2f})"
                    if det.get("position_3d"):
                        lbl += f" | {det['position_3d']['distance']:.2f}m"
                    cv2.putText(annotated, lbl, (l, max(20, t - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)

                # Raw image (lazy: only send if subscribed)
                if args.enable_raw and img_raw_pub.get_subscription_count() > 0:
                    raw_msg = br.cv2_to_imgmsg(annotated, encoding="bgr8")
                    raw_msg.header.stamp = now_msg
                    raw_msg.header.frame_id = DEFAULT_CAMERA_FRAME
                    img_raw_pub.publish(raw_msg)

                # Compressed image (~20KB)
                succ, enc = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 60])
                if succ:
                    comp_msg = CompressedImage()
                    comp_msg.header.stamp = now_msg
                    comp_msg.header.frame_id = DEFAULT_CAMERA_FRAME
                    comp_msg.format = "jpeg"
                    comp_msg.data = enc.tobytes()
                    img_comp_pub.publish(comp_msg)

                for det in cached_dets:
                    pos = det.get("position_3d")
                    if pos:
                        p = PointStamped()
                        p.header.stamp = now_msg
                        p.header.frame_id = DEFAULT_CAMERA_FRAME
                        p.point.x, p.point.y, p.point.z = float(pos["x"]), float(pos["y"]), float(pos["z"])
                        pos_pub.publish(p)
                        break

            rclpy.spin_once(node, timeout_sec=0.0)

    except KeyboardInterrupt:
        print("\n[SYSTEM] Interrupted by user.")
    finally:
        pipeline.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("[SYSTEM] RealSense Person Finder closed.")


# ================================================================
# CLI Argument Parser & Entry Point
# ================================================================
def main():
    parser = argparse.ArgumentParser(description="Autonomous Person Finder and 3D Map Localization Node")
    parser.add_argument(
        "--source",
        choices=["realsense", "ros"],
        default="realsense",
        help="Image source: 'realsense' (direct hardware RealSense) or 'ros' (subscribe to video_stream.py topics).",
    )
    parser.add_argument(
        "--reference-folder",
        type=str,
        default=DEFAULT_REF_DIR,
        help="Path to directory containing reference face images.",
    )
    parser.add_argument(
        "--person-name",
        type=str,
        default=DEFAULT_TARGET_NAME,
        help="Name to assign to matching person (default: 'Target').",
    )
    parser.add_argument(
        "--target-frame",
        type=str,
        default=DEFAULT_TARGET_FRAME,
        help="Target coordinate frame for person localization (default: 'map').",
    )
    parser.add_argument(
        "--threshold",
        type=float,
        default=DEFAULT_THRESHOLD,
        help="Cosine similarity threshold for face match (default: 0.40).",
    )
    parser.add_argument(
        "--publish-fps",
        type=float,
        default=DEFAULT_PUB_FPS,
        help="ROS compressed video publishing rate in FPS (default: 5.0).",
    )
    parser.add_argument(
        "--process-every-n-frames",
        type=int,
        default=DEFAULT_PROCESS_EVERY_N,
        help="Run inference every N frames (default: 6 for power saving on Jetson).",
    )
    parser.add_argument(
        "--device",
        choices=["auto", "gpu", "cpu"],
        default="gpu",
        help="Inference device: 'gpu' (default), 'cpu', or 'auto'.",
    )
    parser.add_argument(
        "--stop-on-match",
        action="store_true",
        default=False,
        help="Halt robot and pause frontier exploration when target person is found.",
    )
    parser.add_argument(
        "--enable-raw",
        action="store_true",
        default=False,
        help="Enable publishing uncompressed 1MB raw image topic in addition to compressed JPEG.",
    )

    args = parser.parse_args()

    if args.source == "realsense":
        run_direct_realsense(args)
    else:
        rclpy.init()
        node = PersonFinderNode(args)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            print("\n[SYSTEM] Interrupted by user.")
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            print("[SYSTEM] PersonFinderNode shut down.")


if __name__ == "__main__":
    main()
