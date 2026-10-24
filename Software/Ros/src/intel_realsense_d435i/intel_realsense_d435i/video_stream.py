import time
import cv2
import threading

import rclpy
import numpy as np
import pyrealsense2 as rs

from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge

# Depth=1, best-effort: for a real-time feed into a model, you always
# want the FRESHEST frame, not a queue of stale ones. qos_profile_sensor_data
# defaults to a depth of 5, which lets frames back up if the subscriber
# (e.g. your segmentation model) is momentarily slower than the camera.
IMAGE_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)

STREAM_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)


class VideoStream(Node):
    def __init__(self):
        super().__init__('video_stream_node')

        self.frame_width = 640
        self.frame_height = 480
        self.frame_fps = 30

        # ROS publication rate throttle: camera hardware runs at 30 FPS for smooth
        # sensor/exposure stability, but ROS topics only publish at pub_fps (default 6.0 FPS)
        # to prevent overloading WiFi hotspots and ROS DDS network bandwidth.
        self.declare_parameter('pub_fps', 6.0)
        self.pub_fps = float(self.get_parameter('pub_fps').value)

        # Set to False by default: publishing raw colorized depth consumes ~28 MB/s (220 Mbps)
        # of network bandwidth, which instantly crashes WiFi hotspots.
        self.declare_parameter('publish_colorized_depth', False)
        self.publish_colorized_depth = bool(self.get_parameter('publish_colorized_depth').value)

        self.br = CvBridge()
        self.init_camera()

        # Raw topics for local processing nodes
        self.color_pub = self.create_publisher(
            Image, 'camera/color/image_raw', IMAGE_QOS)
        self.depth_pub = self.create_publisher(
            Image, 'camera/depth/image_rect_raw', IMAGE_QOS)

        # Compressed topics for web / rosbridge clients
        self.color_compressed_pub = self.create_publisher(
            CompressedImage, 'camera/color/image_raw/compressed', STREAM_QOS)

        if self.publish_colorized_depth:
            self.depth_color_pub = self.create_publisher(
                Image, 'camera/depth/image_colorized', IMAGE_QOS)
            self.depth_color_compressed_pub = self.create_publisher(
                CompressedImage, 'camera/depth/image_colorized/compressed', STREAM_QOS)

        # Frame capture runs in its own background thread using the
        # BLOCKING wait_for_frames() call, completely decoupled from
        # ROS's timer/executor. This is the standard pattern for camera
        # drivers: the thread naturally paces itself to the camera's
        # real frame rate, with no independent timer fighting it and
        # no unreliable non-blocking polling that can silently return
        # empty framesets forever.
        self._running = True
        self._capture_thread = threading.Thread(
            target=self.capture_loop, daemon=True)
        self._capture_thread.start()

        self.get_logger().info('[CAMERA]: Starting Intel RealSense D435i stream...')

    def init_camera(self):
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        
        # Change rs.format.mjpeg to rs.format.bgr8
        self.config.enable_stream(
            rs.stream.color, self.frame_width, self.frame_height,
            rs.format.bgr8, self.frame_fps)
        
        self.config.enable_stream(
            rs.stream.depth, self.frame_width, self.frame_height,
            rs.format.z16, self.frame_fps)

        self.profile = self.pipeline.start(self.config)

        # RealSense color sensors default to "auto exposure priority",
        # which lets the camera silently STRETCH exposure time (and
        # therefore drop below your requested fps) in low light. For a
        # locked, consistent 60fps feed — important for a model
        # expecting steady frame timing — disable this.
        color_sensor = self.profile.get_device().first_color_sensor()
        if color_sensor.supports(rs.option.auto_exposure_priority):
            color_sensor.set_option(rs.option.auto_exposure_priority, 0)

        align_to = rs.stream.color
        self.align = rs.align(align_to)

        if self.publish_colorized_depth:
            self.colorizer = rs.colorizer()

    def capture_loop(self):
        # Runs on the background thread for the lifetime of the node.
        # wait_for_frames() blocks until the camera actually has a new
        # frame ready, so this loop paces itself at the camera's true
        # frame rate with no separate timer to fall out of sync with.
        last_pub_time = 0.0
        min_pub_interval = 1.0 / max(1.0, self.pub_fps)

        while self._running and rclpy.ok():
            try:
                frames = self.pipeline.wait_for_frames(timeout_ms=1000)
            except RuntimeError:
                # Timed out waiting for a frame (e.g. USB hiccup).
                # Log and keep trying rather than crashing the thread.
                self.get_logger().warn(
                    '[CAMERA]: Timed out waiting for frames, retrying...')
                continue

            # Bandwidth throttle: drop frames between pub intervals so the camera runs
            # smoothly at 30 FPS locally, but publishes over ROS at the requested pub_fps.
            now_t = time.perf_counter()
            if (now_t - last_pub_time) < min_pub_interval:
                continue
            last_pub_time = now_t

            aligned_frames = self.align.process(frames)
            color_frame = aligned_frames.get_color_frame()
            depth_frame = aligned_frames.get_depth_frame()

            if not color_frame or not depth_frame:
                self.get_logger().warn('[CAMERA]: Dropped an incomplete frame set.')
                continue

            stamp = self.get_clock().now().to_msg()

            # Lazy publishing: Only convert and publish topics if there are active subscribers!
            # This completely stops gigabytes of unneeded raw camera data from flooding the WiFi hotspot.
            try:
                if self.color_pub.get_subscription_count() > 0:
                    color_msg = self.br.cv2_to_imgmsg(color_image, encoding='bgr8')
                    color_msg.header.stamp = stamp
                    color_msg.header.frame_id = 'camera_color_optical_frame'
                    self.color_pub.publish(color_msg)

                if self.depth_pub.get_subscription_count() > 0:
                    depth_msg = self.br.cv2_to_imgmsg(depth_image, encoding='16UC1')
                    depth_msg.header.stamp = stamp
                    depth_msg.header.frame_id = 'camera_depth_optical_frame'
                    self.depth_pub.publish(depth_msg)

                # --- Publish compressed color image only if someone is watching ---
                if self.color_compressed_pub.get_subscription_count() > 0:
                    succ, enc_color = cv2.imencode('.jpg', color_image, [cv2.IMWRITE_JPEG_QUALITY, 65])
                    if succ:
                        comp_color_msg = CompressedImage()
                        comp_color_msg.header.stamp = stamp
                        comp_color_msg.header.frame_id = 'camera_color_optical_frame'
                        comp_color_msg.format = 'jpeg'
                        comp_color_msg.data = enc_color.tobytes()
                        self.color_compressed_pub.publish(comp_color_msg)

                # --- Optional colorized depth, only if enabled and subscribed ---
                if self.publish_colorized_depth and (
                    self.depth_color_pub.get_subscription_count() > 0 or
                    self.depth_color_compressed_pub.get_subscription_count() > 0
                ):
                    depth_color_frame = self.colorizer.colorize(depth_frame)
                    depth_color_image = np.asanyarray(depth_color_frame.get_data())

                    if self.depth_color_pub.get_subscription_count() > 0:
                        depth_color_msg = self.br.cv2_to_imgmsg(depth_color_image, encoding='bgr8')
                        depth_color_msg.header.stamp = stamp
                        depth_color_msg.header.frame_id = 'camera_depth_optical_frame'
                        self.depth_color_pub.publish(depth_color_msg)

                    if self.depth_color_compressed_pub.get_subscription_count() > 0:
                        succ_d, enc_depth = cv2.imencode('.jpg', depth_color_image, [cv2.IMWRITE_JPEG_QUALITY, 65])
                        if succ_d:
                            comp_depth_msg = CompressedImage()
                            comp_depth_msg.header.stamp = stamp
                            comp_depth_msg.header.frame_id = 'camera_depth_optical_frame'
                            comp_depth_msg.format = 'jpeg'
                            comp_depth_msg.data = enc_depth.tobytes()
                            self.depth_color_compressed_pub.publish(comp_depth_msg)
            except rclpy.executors.ExternalShutdownException:
                break
            except Exception:
                if rclpy.ok():
                    raise
                break

    def destroy_node(self):
        self._running = False
        self._capture_thread.join(timeout=2.0)
        self.pipeline.stop()
        self.get_logger().info(
            "[CAMERA]: Shutting down streams and cleaning up system environment...")
        self.get_logger().info("[SYSTEM]: Exit completed cleanly.")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    vs_node = VideoStream()
    try:
        rclpy.spin(vs_node)
    except KeyboardInterrupt:
        pass
    finally:
        vs_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
