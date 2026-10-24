 #!/usr/bin/env python3
"""
Autonomous Map Search & Coverage Navigator
==========================================
Method B: Autonomous Room & Map Exploration over an Existing Map.

Features:
1. Subscribes to the static /map (OccupancyGrid) from Nav2 / Map Server.
2. Automatically generates safe search waypoints throughout all free space
   (with obstacle clearance and smooth nearest-neighbor route ordering).
3. Systematically navigates the robot room-by-room using Nav2 BasicNavigator.
4. Optionally performs a panoramic scan (in-place rotation) at each search post.
5. Monitors /camera/face_recognition/target_found from person_finder_node.py.
6. The instant the target person is found:
   - Cancels the active Nav2 navigation goal.
   - Halts the robot immediately.
   - Pinned 3D markers and dynamic TF (map -> person_<name>) remain live on the map.
7. Publishes /search/patrol_route_markers (MarkerArray) so the search route is
   clearly visible in RViz.
"""

import sys
import time
import math
import argparse
from typing import List, Tuple

import cv2
import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
    from nav_msgs.msg import OccupancyGrid
    from geometry_msgs.msg import PoseStamped, Point
    from std_msgs.msg import Bool
    from visualization_msgs.msg import Marker, MarkerArray
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
except ImportError as exc:
    print(f"[FATAL] ROS 2 / Nav2 imports failed: {exc}")
    print("[INFO] Please source ROS 2 Humble before running:")
    print("       source /opt/ros/humble/setup.bash")
    sys.exit(1)


def euler_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Converts a yaw angle (radians) to a ROS quaternion (x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class MapCoveragePlanner:
    """
    Computes reachable obstacle-safe coverage inspection waypoints from an OccupancyGrid
    using Flood-Fill (BFS) starting from the robot's pose.
    Guarantees zero points outside building walls or in unreachable areas.
    """

    @staticmethod
    def generate_waypoints(
        grid_msg: OccupancyGrid,
        start_x: float = 0.0,
        start_y: float = 0.0,
        spacing_m: float = 1.8,
        min_wall_dist_m: float = 0.45,
    ) -> List[Tuple[float, float, float]]:
        """
        Samples safe free-space search waypoints strictly within the contiguous room
        enclosed by the walls (flood-fill from robot start pose).
        Returns a list of (x_m, y_m, yaw_rad).
        """
        from collections import deque

        w = grid_msg.info.width
        h = grid_msg.info.height
        res = grid_msg.info.resolution
        origin_x = grid_msg.info.origin.position.x
        origin_y = grid_msg.info.origin.position.y

        raw_data = np.array(grid_msg.data, dtype=np.int8).reshape((h, w))

        # Binary image: 255 for strictly free space (cell == 0), 0 for walls (>50) and unknown (-1)
        free_mask = np.where(raw_data == 0, 255, 0).astype(np.uint8)

        # Distance transform: distance (in meters) to the nearest black wall or obstacle
        dist_px = cv2.distanceTransform(free_mask, cv2.DIST_L2, 5)
        dist_m = dist_px * res

        # Convert robot start position to map grid indices
        c_start = int((start_x - origin_x) / res)
        r_start = int((start_y - origin_y) / res)
        c_start = max(0, min(w - 1, c_start))
        r_start = max(0, min(h - 1, r_start))

        # If start cell is not completely free, search immediate neighborhood for closest free cell
        if raw_data[r_start, c_start] != 0 or dist_m[r_start, c_start] < 0.15:
            found_free = False
            for radius in range(1, int(1.5 / res)):
                for dr in range(-radius, radius + 1):
                    for dc in range(-radius, radius + 1):
                        nr, nc = r_start + dr, c_start + dc
                        if 0 <= nr < h and 0 <= nc < w and raw_data[nr, nc] == 0 and dist_m[nr, nc] >= 0.20:
                            r_start, c_start = nr, nc
                            found_free = True
                            break
                    if found_free:
                        break
                if found_free:
                    break

        print(f"[PLANNER] Starting Flood-Fill BFS from robot pose ({start_x:+.2f}m, {start_y:+.2f}m) -> Grid cell [{r_start}, {c_start}]")

        # ── Flood-Fill (BFS) through connected interior free space ──
        # Walls (raw_data > 50) and unknown space (raw_data < 0) are absolute barriers.
        # This traps the flood-fill strictly inside the rooms/corridors where the robot lives.
        passable_clearance_m = max(0.18, min_wall_dist_m * 0.40)
        visited = np.zeros((h, w), dtype=bool)
        reachable = np.zeros((h, w), dtype=bool)

        queue = deque([(r_start, c_start)])
        visited[r_start, c_start] = True

        directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

        while queue:
            r, c = queue.popleft()
            reachable[r, c] = True

            for dr, dc in directions:
                nr, nc = r + dr, c + dc
                if 0 <= nr < h and 0 <= nc < w and not visited[nr, nc]:
                    visited[nr, nc] = True
                    # Only traverse contiguous white cells with enough width to pass through
                    if raw_data[nr, nc] == 0 and dist_m[nr, nc] >= passable_clearance_m:
                        queue.append((nr, nc))

        reachable_count = np.count_nonzero(reachable)
        print(f"[PLANNER] Discovered {reachable_count} contiguous floor cells strictly inside walls.")

        # Step size in pixels for grid search posts
        step_px = max(2, int(round(spacing_m / res)))
        candidate_points = []

        # Sample grid posts ONLY from the reachable interior floor
        for r in range(step_px // 2, h, step_px):
            for c in range(step_px // 2, w, step_px):
                # Must be reachable from robot start AND safely away from all walls
                if reachable[r, c] and dist_m[r, c] >= min_wall_dist_m:
                    x_m = origin_x + (c + 0.5) * res
                    y_m = origin_y + (r + 0.5) * res
                    candidate_points.append((x_m, y_m))

        if not candidate_points:
            print("[WARN] No candidate points met spacing & clearance inside reachable space.")
            print("[TIP] Try reducing --min-wall-dist (e.g. 0.35) or --spacing (e.g. 1.5).")
            return []

        print(f"[PLANNER] Generated {len(candidate_points)} safe search posts inside the room walls.")

        # Order waypoints using Nearest Neighbor TSP starting from current robot position
        ordered_pts = []
        unvisited = list(candidate_points)
        current = (start_x, start_y)

        while unvisited:
            closest_idx = min(
                range(len(unvisited)),
                key=lambda i: (unvisited[i][0] - current[0]) ** 2 + (unvisited[i][1] - current[1]) ** 2,
            )
            current = unvisited.pop(closest_idx)
            ordered_pts.append(current)

        # Compute heading angles towards the next waypoint
        waypoints_with_yaw = []
        for i in range(len(ordered_pts)):
            x, y = ordered_pts[i]
            if i < len(ordered_pts) - 1:
                next_x, next_y = ordered_pts[i + 1]
                yaw = math.atan2(next_y - y, next_x - x)
            else:
                yaw = waypoints_with_yaw[-1][2] if waypoints_with_yaw else 0.0
            waypoints_with_yaw.append((x, y, yaw))

        return waypoints_with_yaw


class MapSearchNavigatorNode(Node):
    """ROS 2 Node handling /map subscriber, route marker publishing, and target detection callback."""

    def __init__(self):
        super().__init__("map_search_navigator")
        self.latest_map = None
        self.target_found = False

        # Transient Local QoS to receive latching map from map_server
        map_qos = QoSProfile(
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, "/map", self._map_callback, map_qos)

        # Target detection trigger from person_finder_node.py
        self.create_subscription(
            Bool, "camera/face_recognition/target_found", self._target_found_callback, 10
        )

        import tf2_ros
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # RViz Route Visualization Publisher
        self.route_marker_pub = self.create_publisher(
            MarkerArray, "/search/patrol_route_markers", 10
        )

    def get_robot_pose_and_yaw(self, max_wait_sec: float = 3.0) -> Tuple[float, float, float]:
        """Looks up the current robot pose (x, y, yaw) in the map frame with active spinning."""
        t_end = time.perf_counter() + max_wait_sec
        while time.perf_counter() < t_end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                t = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
                q = t.transform.rotation
                siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
                cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                yaw = math.atan2(siny_cosp, cosy_cosp)
                return (float(t.transform.translation.x), float(t.transform.translation.y), yaw)
            except Exception:
                pass
        self.get_logger().warn("[TF] Could not determine robot pose from TF (map -> base_link). Falling back to (0.0, 0.0, 0.0).")
        return (0.0, 0.0, 0.0)

    def get_robot_pose(self) -> Tuple[float, float]:
        x, y, _ = self.get_robot_pose_and_yaw()
        return (x, y)

    def _map_callback(self, msg: OccupancyGrid):
        if self.latest_map is None:
            self.get_logger().info(
                f"[MAP] Received static map: {msg.info.width}x{msg.info.height} "
                f"at {msg.info.resolution:.3f} m/pixel"
            )
        self.latest_map = msg

    def _target_found_callback(self, msg: Bool):
        if msg.data and not self.target_found:
            self.target_found = True
            self.get_logger().info(
                "\n"
                "***********************************************************\n"
                "*** [TARGET DETECTED] Person found by person_finder_node! ***\n"
                "*** Aborting navigation and holding robot position.      ***\n"
                "***********************************************************\n"
            )

    def publish_route_markers(self, waypoints: List[Tuple[float, float, float]]):
        """Publishes spheres, lines, and orientation arrows in RViz for the planned search route."""
        if not waypoints:
            return

        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        # 1. Waypoint Spheres
        for idx, (x, y, yaw) in enumerate(waypoints):
            sp = Marker()
            sp.header.frame_id = "map"
            sp.header.stamp = stamp
            sp.ns = "search_waypoints"
            sp.id = idx
            sp.type = Marker.SPHERE
            sp.action = Marker.ADD
            sp.pose.position.x = float(x)
            sp.pose.position.y = float(y)
            sp.pose.position.z = 0.15
            sp.pose.orientation.w = 1.0
            sp.scale.x = 0.25
            sp.scale.y = 0.25
            sp.scale.z = 0.25
            sp.color.r = 0.1
            sp.color.g = 0.6
            sp.color.b = 1.0
            sp.color.a = 0.8
            ma.markers.append(sp)

        # 2. Connecting Route Line
        line = Marker()
        line.header.frame_id = "map"
        line.header.stamp = stamp
        line.ns = "search_route_path"
        line.id = 9999
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.05
        line.color.r = 0.0
        line.color.g = 0.8
        line.color.b = 0.9
        line.color.a = 0.7
        for x, y, _ in waypoints:
            p = Point()
            p.x, p.y, p.z = float(x), float(y), 0.1
            line.points.append(p)
        ma.markers.append(line)

        self.route_marker_pub.publish(ma)


# ================================================================
# Main Search Execution Loop
# ================================================================
def run_search(args):
    rclpy.init()
    node = MapSearchNavigatorNode()
    navigator = BasicNavigator()

    print("[NAV2] Waiting for Nav2 to activate...")
    navigator.waitUntilNav2Active()
    print("[NAV2] Nav2 is fully active and ready.")

    # Wait for /map to be published by map_server
    print("[MAP] Waiting for /map topic...")
    timeout_t = time.perf_counter() + 15.0
    while node.latest_map is None and rclpy.ok() and time.perf_counter() < timeout_t:
        rclpy.spin_once(node, timeout_sec=0.2)

    if node.latest_map is None:
        print("[ERROR] Timed out waiting for /map. Ensure Nav2 / map_server is running.")
        node.destroy_node()
        rclpy.shutdown()
        return

    # Record Starting Home Pose for Return-to-Home
    home_x, home_y, home_yaw = node.get_robot_pose_and_yaw()
    print(f"[NAV2] Starting Home Pose recorded: X={home_x:+.2f}m, Y={home_y:+.2f}m (Yaw={math.degrees(home_yaw):.1f}°)")

    # Generate or load search waypoints
    if args.waypoints_file:
        import yaml
        print(f"[PLANNER] Loading custom waypoints from: {args.waypoints_file}")
        with open(args.waypoints_file, "r") as f:
            raw_wps = yaml.safe_load(f)
        waypoints = [(float(wp["x"]), float(wp["y"]), float(wp.get("yaw", 0.0))) for wp in raw_wps]
    else:
        print(f"[PLANNER] Computing reachable interior search route (spacing: {args.spacing}m, wall clearance: {args.min_wall_dist}m)...")
        waypoints = MapCoveragePlanner.generate_waypoints(
            node.latest_map,
            start_x=home_x,
            start_y=home_y,
            spacing_m=args.spacing,
            min_wall_dist_m=args.min_wall_dist,
        )

    if not waypoints:
        print("[ERROR] No waypoints available for search.")
        node.destroy_node()
        rclpy.shutdown()
        return

    # Publish route visualization in RViz
    node.publish_route_markers(waypoints)

    print("\n=======================================================")
    print(f" Starting Autonomous Map Search across {len(waypoints)} waypoints")
    print(f" Initial start spin: {args.spin_at_start} ({math.degrees(args.start_spin_dist):.0f}°)")
    print(f" Spin at waypoints: {args.spin_at_waypoint} (Corners only: {args.spin_corners_only})")
    print(f" Return to home when finished: {args.return_home} | Loop: {args.loop}")
    print(" Press Ctrl+C at any time to cancel search.")
    print("=======================================================\n")

    # ── Initial Panoramic Scan at Start Position ──
    if args.spin_at_start and not node.target_found:
        print(f"[SEARCH] Performing initial panoramic camera scan at start position ({math.degrees(args.start_spin_dist):.0f}°)...")
        navigator.spin(spin_dist=args.start_spin_dist, time_allowance=25)
        while not navigator.isTaskComplete():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.target_found:
                print("[SEARCH] Target spotted during initial start scan! Cancelling spin...")
                navigator.cancelTask()
                break

        if node.target_found:
            print(
                "\n=======================================================\n"
                ">>> MISSION ACCOMPLISHED: TARGET LOCATED AT START POSITION! <<<\n"
                "    Permanent Static TF 'target_<name>_final' is latched on map.\n"
                "    3D Marker pinned in RViz.\n"
                "=======================================================\n"
            )
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            return
        else:
            print("[SEARCH] Start position scan complete. Proceeding to search waypoints...\n")

    iteration = 0
    try:
        while rclpy.ok():
            iteration += 1
            if iteration > 1 and not args.loop:
                print("[SEARCH] All search posts visited. Search tour complete.")
                break

            for idx, (x, y, yaw) in enumerate(waypoints):
                rclpy.spin_once(node, timeout_sec=0.0)

                # Check if person_finder_node has discovered the target person
                if node.target_found:
                    print("[SEARCH] Target person found! Halting search loop.")
                    break

                # Create Nav2 target pose
                target_pose = PoseStamped()
                target_pose.header.frame_id = "map"
                target_pose.header.stamp = node.get_clock().now().to_msg()
                target_pose.pose.position.x = float(x)
                target_pose.pose.position.y = float(y)
                target_pose.pose.position.z = 0.0
                qx, qy, qz, qw = euler_to_quaternion(yaw)
                target_pose.pose.orientation.x = qx
                target_pose.pose.orientation.y = qy
                target_pose.pose.orientation.z = qz
                target_pose.pose.orientation.w = qw

                print(f"[NAV2] Visiting Search Post [{idx + 1}/{len(waypoints)}]: X={x:+.2f}m, Y={y:+.2f}m (Yaw={math.degrees(yaw):.1f}°)")
                navigator.goToPose(target_pose)

                # Monitor navigation progress while listening for target detection
                while not navigator.isTaskComplete():
                    rclpy.spin_once(node, timeout_sec=0.1)

                    if node.target_found:
                        print("[NAV2] Target spotted during transit! Cancelling navigation goal...")
                        navigator.cancelTask()
                        break

                if node.target_found:
                    # Allow Nav2 cancellation to settle completely
                    t_cancel_end = time.perf_counter() + 2.0
                    while not navigator.isTaskComplete() and time.perf_counter() < t_cancel_end:
                        rclpy.spin_once(node, timeout_sec=0.1)
                    break

                result = navigator.getResult()
                if result == TaskResult.SUCCEEDED:
                    print(f"[NAV2] Reached Search Post [{idx + 1}/{len(waypoints)}].")

                    # Check if this post is a corner/turn (heading changes > 40° or end of line)
                    is_corner = False
                    if idx == len(waypoints) - 1:
                        is_corner = True
                    else:
                        diff = abs(waypoints[idx + 1][2] - waypoints[idx][2])
                        diff = (diff + math.pi) % (2.0 * math.pi) - math.pi
                        if abs(diff) > math.radians(40):
                            is_corner = True

                    should_spin = args.spin_at_waypoint and (not args.spin_corners_only or is_corner)

                    if should_spin and not node.target_found:
                        print(f"[SEARCH] Corner/turn detected ({idx + 1}/{len(waypoints)})! Performing panoramic scan...")
                        navigator.spin(spin_dist=3.14, time_allowance=10)
                        while not navigator.isTaskComplete():
                            rclpy.spin_once(node, timeout_sec=0.1)
                            if node.target_found:
                                print("[SEARCH] Target spotted during scan! Cancelling spin...")
                                navigator.cancelTask()
                                break

                        if node.target_found:
                            t_cancel_end = time.perf_counter() + 2.0
                            while not navigator.isTaskComplete() and time.perf_counter() < t_cancel_end:
                                rclpy.spin_once(node, timeout_sec=0.1)
                            break
                    elif not is_corner:
                        print(f"[SEARCH] Straight corridor — skipping rotation and proceeding directly.")

                elif result == TaskResult.CANCELED:
                    print("[NAV2] Navigation task was cancelled.")
                    break
                elif result == TaskResult.FAILED:
                    print(f"[WARN] Failed to reach post [{idx + 1}/{len(waypoints)}]. Skipping to next...")

            if node.target_found:
                print(
                    "\n=======================================================\n"
                    ">>> MISSION ACCOMPLISHED: TARGET LOCATED ON THE MAP! <<<\n"
                    "    Permanent Static TF 'target_<name>_final' is latched on map.\n"
                    "    3D Marker pinned in RViz.\n"
                    "=======================================================\n"
                )
                break

        # ── Return to Home Starting Position ──
        if args.return_home and rclpy.ok():
            print(f"\n[NAV2] Search ended. Returning to Home position (X={home_x:+.2f}m, Y={home_y:+.2f}m)...")
            # Ensure Nav2 action server is fully ready to accept the return home goal
            time.sleep(1.0)
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.1)

            home_pose = PoseStamped()
            home_pose.header.frame_id = "map"
            home_pose.header.stamp = node.get_clock().now().to_msg()
            home_pose.pose.position.x = float(home_x)
            home_pose.pose.position.y = float(home_y)
            home_pose.pose.position.z = 0.0
            qx, qy, qz, qw = euler_to_quaternion(home_yaw)
            home_pose.pose.orientation.x = qx
            home_pose.pose.orientation.y = qy
            home_pose.pose.orientation.z = qz
            home_pose.pose.orientation.w = qw

            goal_accepted = navigator.goToPose(home_pose)
            if not goal_accepted:
                print("[ERROR] Return-to-home goal was rejected by Nav2!")
            else:
                last_fb_time = 0.0
                while not navigator.isTaskComplete():
                    rclpy.spin_once(node, timeout_sec=0.1)
                    now = time.perf_counter()
                    if now - last_fb_time > 3.0:
                        last_fb_time = now
                        fb = navigator.getFeedback()
                        if fb and hasattr(fb, 'distance_remaining'):
                            print(f"[NAV2] Returning home: {fb.distance_remaining:.2f}m remaining...")

                res = navigator.getResult()
                if res == TaskResult.SUCCEEDED:
                    print("[NAV2] Robot successfully returned to Home position.")
                elif res == TaskResult.CANCELED:
                    print("[NAV2] Return to home goal was cancelled.")
                elif res == TaskResult.FAILED:
                    print("[WARN] Return to home goal failed to reach exact position (obstacle or tolerance reached).")
                else:
                    print(f"[NAV2] Return to home finished with status: {res}")

    except KeyboardInterrupt:
        print("\n[SYSTEM] Search cancelled by user.")
        navigator.cancelTask()

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("[SYSTEM] Search navigator closed.")


# ================================================================
# CLI Argument Parser & Entry Point
# ================================================================
def main():
    parser = argparse.ArgumentParser(
        description="Autonomous Map Search & Coverage Navigator (Method B for existing maps)"
    )
    parser.add_argument(
        "--spacing",
        type=float,
        default=1.8,
        help="Coverage grid spacing in meters between search posts (default: 1.8m).",
    )
    parser.add_argument(
        "--min-wall-dist",
        type=float,
        default=0.45,
        help="Minimum safety clearance from walls/obstacles in meters (default: 0.45m).",
    )
    parser.add_argument(
        "--waypoints-file",
        type=str,
        default=None,
        help="Optional YAML file path containing custom room waypoints [{x: ..., y: ..., yaw: ...}].",
    )
    parser.add_argument(
        "--spin-at-start",
        action="store_true",
        default=True,
        help="Perform initial panoramic camera scan at start position before moving (default: True).",
    )
    parser.add_argument(
        "--no-spin-at-start",
        dest="spin_at_start",
        action="store_false",
        help="Skip initial panoramic scan at start position.",
    )
    parser.add_argument(
        "--start-spin-dist",
        "-start-spin-dist",
        type=float,
        default=6.28,
        help="Angle in radians for start position panoramic scan (default: 6.28 rad / 360°).",
    )
    parser.add_argument(
        "--spin-at-waypoint",
        action="store_true",
        default=True,
        help="Perform panoramic camera scan at search posts (default: True).",
    )
    parser.add_argument(
        "--no-spin",
        dest="spin_at_waypoint",
        action="store_false",
        help="Disable all panoramic scanning.",
    )
    parser.add_argument(
        "--spin-corners-only",
        action="store_true",
        default=True,
        help="Only spin at corners / turns when traversing in a line (default: True).",
    )
    parser.add_argument(
        "--spin-all-posts",
        dest="spin_corners_only",
        action="store_false",
        help="Spin at every single search post even along straight lines.",
    )
    parser.add_argument(
        "--return-home",
        action="store_true",
        default=True,
        help="Return robot to starting home pose when search finishes or target is found (default: True).",
    )
    parser.add_argument(
        "--no-return-home",
        dest="return_home",
        action="store_false",
        help="Hold robot position where target was found instead of returning home.",
    )
    parser.add_argument(
        "--loop",
        action="store_true",
        default=False,
        help="Continuously loop through waypoints until the target person is found.",
    )

    args = parser.parse_args()
    run_search(args)


if __name__ == "__main__":
    main()
