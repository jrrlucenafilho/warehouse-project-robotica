#!/usr/bin/env python3
"""Task-level behaviour tree for the warehouse challenge (ROS 2 Humble).

The node has two clearly separated responsibilities:

1. **Task planning** - optimise the order of the pending logistics tasks and
   submit it to the evaluator (``/challenge04/commands``).
2. **Task execution** - drive each task with a small behaviour tree:
   ``NavigateToStation -> CompleteTask``.  Navigation itself is delegated to
   Nav2's ``navigate_to_pose`` action (which also uses a behaviour tree).

Dynamic replanning is a first-class branch of the tree.  When the evaluator
publishes ``DYNAMIC_CHANGE`` the executing branch is aborted, any Nav2 goal is
cancelled, a fresh mission is fetched, a new optimal plan is submitted and the
``replan_ack`` command is sent before execution resumes.  The blocked station
(``PACK_A``) is never used as a navigation goal after the event.
"""

from __future__ import annotations

import json
import math
import struct
import time
from collections import deque
from typing import Dict, List, Optional

import numpy as np
import py_trees
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger

try:  # fast Euclidean distance transform; optional at runtime
    from scipy.ndimage import distance_transform_edt
except ImportError:  # pragma: no cover - fallback below
    distance_transform_edt = None

from warehouse_robotica.planner import (
    choose_order,
    optimal_order,
    pending_tasks,
    route_ratio,
    task_table,
)

try:  # py_trees >= 2.x
    from py_trees.common import Status
except ImportError:  # pragma: no cover - extremely old py_trees
    from py_trees import Status  # type: ignore


# Default approach orientation (yaw, rad) for each station.  The evaluator
# only validates position, but a sensible heading helps Nav2 and the demo.
DEFAULT_STATION_YAWS = {
    "HOME": 0.0,
    "RACK_A": math.pi,   # shelf is west of the approach point
    "RACK_B": 0.0,       # shelf is east of the approach point
    "RACK_C": 0.0,
    "RACK_D": 0.0,
    "PACK_A": 0.0,
    "PACK_B": 0.0,
    "AUDIT": 0.0,
}


def _yaw_to_quaternion(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def _quaternion_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _angle_difference(a: float, b: float) -> float:
    """Smallest signed difference ``a - b`` wrapped to [-pi, pi]."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _bfs_distance(obstacle: np.ndarray) -> np.ndarray:
    """Fallback 8-connected distance transform when scipy is unavailable."""
    height, width = obstacle.shape
    distance = np.full((height, width), 1e9, dtype=np.float32)
    queue = deque()
    ys, xs = np.nonzero(obstacle)
    for y, x in zip(ys, xs):
        distance[y, x] = 0.0
        queue.append((int(y), int(x)))
    neighbours = (
        (1, 0), (-1, 0), (0, 1), (0, -1),
        (1, 1), (1, -1), (-1, 1), (-1, -1),
    )
    while queue:
        y, x = queue.popleft()
        nd = distance[y, x] + 1.0
        for dy, dx in neighbours:
            ny, nx = y + dy, x + dx
            if 0 <= ny < height and 0 <= nx < width and nd < distance[ny, nx]:
                distance[ny, nx] = nd
                queue.append((ny, nx))
    return distance


def _ray_hits_occupied(
    grid: np.ndarray,
    origin_x: float,
    origin_y: float,
    resolution: float,
    start_x: float,
    start_y: float,
    direction_x: float,
    direction_y: float,
    min_distance: float,
    max_distance: float,
) -> bool:
    """True when the ray enters an occupied map cell in the distance range.

    Uses an Amanatides-Woo grid traversal so every cell along the ray is
    visited exactly once.  Unlike a distance-field proximity test, this only
    reports a real cell crossing, so a beam that merely passes near a shelf is
    not mistaken for one that goes through it.
    """
    if max_distance <= min_distance:
        return False
    height, width = grid.shape
    ix = int(math.floor((start_x - origin_x) / resolution))
    iy = int(math.floor((start_y - origin_y) / resolution))
    if ix < 0 or iy < 0 or ix >= width or iy >= height:
        return False

    if abs(direction_x) < 1e-9:
        step_x = 0
        t_max_x = float("inf")
        t_delta_x = float("inf")
    else:
        step_x = 1 if direction_x > 0.0 else -1
        t_delta_x = resolution / abs(direction_x)
        boundary_x = (ix + (1 if step_x > 0 else 0)) * resolution + origin_x
        t_max_x = (boundary_x - start_x) / direction_x
        if t_max_x <= 0.0:
            t_max_x += t_delta_x

    if abs(direction_y) < 1e-9:
        step_y = 0
        t_max_y = float("inf")
        t_delta_y = float("inf")
    else:
        step_y = 1 if direction_y > 0.0 else -1
        t_delta_y = resolution / abs(direction_y)
        boundary_y = (iy + (1 if step_y > 0 else 0)) * resolution + origin_y
        t_max_y = (boundary_y - start_y) / direction_y
        if t_max_y <= 0.0:
            t_max_y += t_delta_y

    t = 0.0
    # Advance to the first cell at/after ``min_distance`` (robot footprint).
    while t < min_distance:
        if t_max_x < t_max_y:
            ix += step_x
            t = t_max_x
            t_max_x += t_delta_x
        else:
            iy += step_y
            t = t_max_y
            t_max_y += t_delta_y
        if ix < 0 or iy < 0 or ix >= width or iy >= height:
            return False
        if t > max_distance:
            return False

    while t <= max_distance:
        if grid[iy, ix] >= 65:
            return True
        if t_max_x < t_max_y:
            ix += step_x
            t = t_max_x
            t_max_x += t_delta_x
        else:
            iy += step_y
            t = t_max_y
            t_max_y += t_delta_y
        if ix < 0 or iy < 0 or ix >= width or iy >= height:
            return False
    return False


class Nav2Bridge:
    """Small non-blocking wrapper around the Nav2 ``NavigateToPose`` action."""

    IDLE = "idle"
    ACCEPTING = "accepting"
    ACTIVE = "active"
    DONE = "done"
    REJECTED = "rejected"
    ERROR = "error"

    def __init__(self, node: Node, action_name: str):
        self.node = node
        self.client = ActionClient(node, NavigateToPose, action_name)
        self.goal_seq = 0
        self.goal_handle = None
        self.state = self.IDLE
        self.succeeded = False
        self.canceled = False
        self.status = None
        self.error = None

    def ready(self) -> bool:
        return self.client.server_is_ready()

    def _on_goal_response(self, future, seq: int):
        try:
            goal_handle = future.result()
        except Exception as exc:  # pragma: no cover - transport errors
            if seq == self.goal_seq:
                self.state = self.ERROR
                self.error = str(exc)
            return

        if seq != self.goal_seq:
            # A newer goal (or a cancel) superseded this one.
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return

        if not goal_handle.accepted:
            self.state = self.REJECTED
            return

        self.goal_handle = goal_handle
        self.state = self.ACTIVE
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: self._on_result(f, seq))

    def _on_result(self, future, seq: int):
        if seq != self.goal_seq:
            return
        try:
            response = future.result()
            self.status = response.status
            self.succeeded = response.status == GoalStatus.STATUS_SUCCEEDED
            self.canceled = response.status == GoalStatus.STATUS_CANCELED
        except Exception as exc:  # pragma: no cover - transport errors
            self.error = str(exc)
            self.succeeded = False
        self.state = self.DONE

    def send(self, x: float, y: float, yaw: float) -> None:
        self.cancel()
        self.goal_seq += 1
        seq = self.goal_seq
        self.state = self.ACCEPTING
        self.succeeded = False
        self.canceled = False
        self.error = None
        self.status = None

        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        # Leave the stamp at zero: Nav2 then uses the latest available
        # map->odom transform.  Using the wall clock here would make the goal
        # look "too old" against the simulation-time TF published by AMCL.
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        qx, qy, qz, qw = _yaw_to_quaternion(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal.pose = pose

        try:
            future = self.client.send_goal_async(goal)
        except Exception as exc:  # pragma: no cover - transport errors
            self.state = self.ERROR
            self.error = str(exc)
            return
        future.add_done_callback(lambda f: self._on_goal_response(f, seq))

    def cancel(self) -> None:
        # Invalidate all pending callbacks for the previous goal.
        self.goal_seq += 1
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:  # pragma: no cover - best effort
                pass
        self.goal_handle = None
        self.state = self.IDLE
        self.succeeded = False
        self.canceled = False


class MissionContext:
    """Shared state between ROS callbacks and behaviour-tree leaves."""

    def __init__(self, node: Node):
        self.node = node
        self.mission: Optional[dict] = None
        self.score: Optional[dict] = None
        self.robot_xy: Optional[tuple] = None
        self.robot_yaw = 0.0
        self.events: List[dict] = []
        self.completed = set()

        self.started = False
        self.finished = False
        self.dynamic_seen = False
        self.dynamic_pending = False
        self.initial_plan_accepted = False
        self.dynamic_plan_accepted = False
        self.replan_acknowledged = False
        self.plan: List[str] = []
        self.scan_min_front = float("inf")
        self.scan_min_all = float("inf")
        self.scan_history = deque()
        self.odom_speed = 0.0
        self.odom_yaw_rate = 0.0
        self.odom_speed_ref = None
        self.no_pause_until = 0.0
        self.last_approach = (0.0, 0.0, 0.0, 0.0)
        self.last_dodge = (0.0, 0.0, 0.0)
        self.cart_memory = []
        self.cart_memory_pub_at = 0.0
        self.cart_event_at = 0.0
        self.cart_memory_clearance = float(
            node.get_parameter("cart_memory_clearance_m").value
        )
        self.last_course_correct = 0.0
        self.last_relocalize = 0.0
        self.relocalize_count = 0
        self.broad_initial_pose_sent = False
        # Odometry is only used as a relative motion reference.  It never
        # replaces the LiDAR/map pose; it only tells us when AMCL and the
        # wheels disagree by more than physically plausible.
        self.odom_xy = None
        self.odom_yaw = 0.0
        self.odom_offset_ref = None
        # Last confirmed landmark (start or a validated recovery).  Used to
        # reject global-localization hypotheses that jump to a different
        # (symmetric) shelf row.  Evaluator events never set it.
        self.anchor_xy = None
        self.anchor_yaw = 0.0
        self.anchor_odom_xy = None
        self.anchor_odom_yaw = 0.0
        self.map_data = None
        self.map_origin = (0.0, 0.0)
        self.map_resolution = 0.05
        self.map_width = 0
        self.map_height = 0
        self.map_grid = None
        self.map_obstacle_distance = None
        self.map_distance_grad_x = None
        self.map_distance_grad_y = None
        self.scan_match_ratio = None
        self.scan_through_ratio = None
        self.scan_match_checked_at = 0.0
        self.scan_match_last_log = 0.0
        self.scan_mismatch_count = 0
        self._scan_metrics_cache = None
        self._scan_metrics_cache_key = None
        self._scan_metrics_cache_time = 0.0
        self.last_scan = None
        self.amcl_cov_xy = None
        self.amcl_cov_yaw = None
        self.last_amcl_xy = None
        self.last_amcl_time = 0.0
        self.suppress_amcl_jump_until = 0.0
        self.relocalize_until = 0.0
        self.relocalize_pending = False
        self.recovery_locked_until = 0.0
        self.recovery_attempts = 0
        self.recovery_cycles = 0
        self.recovery_hold = False
        self.recovery_resume_pending = False
        self.rescan_active = False
        self.rescan_until = 0.0
        self.rescan_started = 0.0
        self.rescan_accumulated = 0.0
        self.rescan_last_odom_yaw = 0.0
        self.rescan_last_xy = None
        self.rescan_stable_since = 0.0
        self.rescan_speed = float(node.get_parameter("rescan_speed").value)
        self.rescan_duration = float(node.get_parameter("rescan_duration_sec").value)
        if self.rescan_duration <= 0.0:
            self.rescan_duration = (2.0 * math.pi) / max(self.rescan_speed, 0.1)
        self.rescan_min_duration = float(
            node.get_parameter("rescan_min_duration_sec").value
        )
        self.scan_match_enabled = bool(
            node.get_parameter("scan_match_enabled").value
        )
        self.scan_match_mode = str(node.get_parameter("scan_match_mode").value)
        self.scan_match_period = float(
            node.get_parameter("scan_match_period_sec").value
        )
        self.scan_match_threshold = float(
            node.get_parameter("scan_match_threshold").value
        )
        self.scan_match_valid_threshold = float(
            node.get_parameter("scan_match_valid_threshold").value
        )
        self.scan_wall_mismatch_threshold = float(
            node.get_parameter("scan_wall_mismatch_threshold").value
        )
        self.scan_wall_soft_threshold = float(
            node.get_parameter("scan_wall_soft_threshold").value
        )
        self.scan_collapse_ratio = float(
            node.get_parameter("scan_collapse_ratio").value
        )
        self.scan_wall_valid_threshold = float(
            node.get_parameter("scan_wall_valid_threshold").value
        )
        self.scan_match_valid_floor = float(
            node.get_parameter("scan_match_valid_floor").value
        )
        self.scan_min_inliers = int(
            node.get_parameter("scan_min_inliers").value
        )
        self.scan_match_max_distance = float(
            node.get_parameter("scan_match_max_distance_m").value
        )
        self.scan_match_min_beams = int(
            node.get_parameter("scan_match_min_beams").value
        )
        self.scan_match_consecutive = int(
            node.get_parameter("scan_match_consecutive").value
        )
        self.scan_match_range = float(
            node.get_parameter("scan_match_range_m").value
        )
        self.last_pose_recovery = 0.0
        self.last_progress_xy = None
        self.last_progress_time = 0.0

        self.auto_start = bool(node.get_parameter("auto_start").value)
        self.startup_delay = float(node.get_parameter("startup_delay_sec").value)
        self.nav2_start_timeout = float(
            node.get_parameter("nav2_start_timeout_sec").value
        )
        self.navigate_timeout = float(node.get_parameter("navigate_timeout_sec").value)
        self.complete_timeout = float(node.get_parameter("complete_timeout_sec").value)
        self.plan_timeout = float(node.get_parameter("plan_timeout_sec").value)
        self.arrival_grace = float(node.get_parameter("arrival_grace_sec").value)
        self.max_nav_retries = int(node.get_parameter("max_navigation_retries").value)
        self.max_plan_retries = int(node.get_parameter("max_plan_retries").value)
        self.require_nav2 = bool(node.get_parameter("require_nav2").value)
        self.planning_strategy = str(
            node.get_parameter("planning_strategy").value
        )
        self.lidar_stop_enabled = bool(node.get_parameter("lidar_stop_enabled").value)
        self.lidar_stop_distance = float(node.get_parameter("lidar_stop_distance").value)
        self.approach_detect_range = float(
            node.get_parameter("approach_detect_range_m").value
        )
        self.body_radius = float(node.get_parameter("body_radius_m").value)
        self.dodge_clearance = float(
            node.get_parameter("dodge_clearance_m").value
        )
        self.dodge_time = float(node.get_parameter("dodge_time_sec").value)
        self.dodge_speed = float(node.get_parameter("dodge_speed").value)
        self.dodge_turn_rate = float(node.get_parameter("dodge_turn_rate").value)
        self.relocalize_cooldown = float(node.get_parameter("relocalize_cooldown_sec").value)
        self.stuck_timeout = float(node.get_parameter("stuck_timeout_sec").value)
        self.backup_time = float(node.get_parameter("backup_time_sec").value)
        self.backup_speed = float(node.get_parameter("backup_speed").value)
        self.odom_divergence_threshold = float(
            node.get_parameter("odom_divergence_threshold_m").value
        )
        self.recovery_position_tolerance = float(
            node.get_parameter("recovery_position_tolerance_m").value
        )
        self.recovery_lock = float(node.get_parameter("recovery_lock_sec").value)
        self.pose_search_radius = float(
            node.get_parameter("pose_search_radius_m").value
        )
        self.pose_search_step = float(
            node.get_parameter("pose_search_step_m").value
        )
        self.pose_search_yaw = float(
            node.get_parameter("pose_search_yaw_rad").value
        )
        self.pose_search_yaw_step = float(
            node.get_parameter("pose_search_yaw_step_rad").value
        )
        self.pose_search_min_score = float(
            node.get_parameter("pose_search_min_score").value
        )
        self.course_correct_min_m = float(
            node.get_parameter("course_correct_min_m").value
        )
        self.course_correct_min_yaw = float(
            node.get_parameter("course_correct_min_yaw_rad").value
        )
        self.max_recovery_attempts = int(
            node.get_parameter("max_recovery_attempts").value
        )
        self.max_recovery_cycles = int(
            node.get_parameter("max_recovery_cycles").value
        )

        yaw_overrides = json.loads(str(node.get_parameter("station_yaws").value or "{}"))
        offsets = json.loads(
            str(node.get_parameter("station_goal_offsets").value or "{}")
        )
        self.station_goal_offsets = {
            str(name): (float(value[0]), float(value[1]))
            for name, value in offsets.items()
        }
        self.station_yaws = dict(DEFAULT_STATION_YAWS)
        self.station_yaws.update({k: float(v) for k, v in yaw_overrides.items()})

        self.nav2 = Nav2Bridge(node, str(node.get_parameter("nav2_action").value))

    @property
    def phase(self) -> str:
        if self.dynamic_seen:
            return "DYNAMIC"
        if self.mission:
            return str(self.mission.get("phase", "INITIAL"))
        return "INITIAL"

    def station_yaw(self, station_name: str) -> float:
        return float(self.station_yaws.get(station_name, 0.0))

    def send_command(self, payload: dict) -> None:
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.node.command_pub.publish(msg)
        self.node.get_logger().info("CMD -> %s" % msg.data)

    def send_velocity(self, linear_x: float, angular_z: float = 0.0) -> None:
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.node.cmd_vel_pub.publish(msg)

    def stop_velocity(self) -> None:
        self.send_velocity(0.0, 0.0)

    def lidar_obstacle_close(self) -> bool:
        return self.lidar_stop_enabled and self.scan_min_front < self.lidar_stop_distance

    def remember_cart(self, msg) -> None:
        """Record the map position of a close, non-mapped cluster.

        The point is only stored when it is within 1.5 m and more than 0.35 m
        from the static map, so mapped shelves are ignored.  Positions are
        deduplicated and capped, and published as /cart_memory for the global
        costmap to plan around on later legs.
        """
        if msg is None or self.robot_xy is None:
            return
        if time.monotonic() - self.cart_event_at > 2.5:
            return
        if self.map_obstacle_distance is None or not msg.ranges:
            return
        if msg.angle_increment <= 0.0:
            return
        size = len(msg.ranges)
        half = int(math.radians(110.0) / msg.angle_increment)
        center = int((0.0 - msg.angle_min) / msg.angle_increment)
        best = float("inf")
        best_angle = None
        for offset in range(-half, half + 1):
            value = msg.ranges[(center + offset) % size]
            if math.isfinite(value) and value >= msg.range_min and value < best:
                best = value
                best_angle = msg.angle_min + ((center + offset) % size) * msg.angle_increment
        if best_angle is None or best > 1.5:
            return
        x = self.robot_xy[0] + best * math.cos(self.robot_yaw + best_angle)
        y = self.robot_xy[1] + best * math.sin(self.robot_yaw + best_angle)
        origin_x, origin_y = self.map_origin
        resolution = self.map_resolution
        height, width = self.map_obstacle_distance.shape
        ix = int((x - origin_x) / resolution)
        iy = int((y - origin_y) / resolution)
        if ix < 0 or iy < 0 or ix >= width or iy >= height:
            return
        if float(self.map_obstacle_distance[iy, ix]) <= 0.35:
            return
        for px, py in self.cart_memory:
            if math.hypot(x - px, y - py) < 0.40:
                return
        self.cart_memory.append((x, y))
        if len(self.cart_memory) > 120:
            self.cart_memory.pop(0)
        now = time.monotonic()
        if now - getattr(self, "cart_memory_log_at", 0.0) > 3.0:
            self.cart_memory_log_at = now
            self.node.get_logger().info(
                "[MISSAO] Memoria de carrinho: %d ponto(s); ultimo em "
                "(%.2f, %.2f)." % (len(self.cart_memory), x, y)
            )
        if now - self.cart_memory_pub_at > 0.5:
            self.cart_memory_pub_at = now
            self.publish_cart_memory()

    def publish_cart_memory(self) -> None:
        if self.node is None:
            return
        msg = PointCloud2()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.height = 1
        points_per_entry = 9 if self.cart_memory_clearance > 0.0 else 1
        msg.width = len(self.cart_memory) * points_per_entry
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(self.cart_memory) * points_per_entry
        msg.is_dense = True
        data = bytearray()
        radius = max(0.0, self.cart_memory_clearance)
        ring = [
            (math.cos(2.0 * math.pi * i / 8.0), math.sin(2.0 * math.pi * i / 8.0))
            for i in range(8)
        ]
        for x, y in self.cart_memory:
            data += struct.pack("<fff", float(x), float(y), 0.25)
            if radius > 0.0:
                for dx, dy in ring:
                    data += struct.pack(
                        "<fff", float(x + radius * dx), float(y + radius * dy), 0.25
                    )
        msg.data = bytes(data)
        self.node.cart_memory_pub.publish(msg)

    def rear_clearance(self, half_deg=35.0):
        """Minimum range behind the robot (for a safe reverse)."""
        msg = self.last_scan
        if msg is None or not msg.ranges or msg.angle_increment <= 0.0:
            return float("inf")
        size = len(msg.ranges)
        center = int(
            (math.radians(180.0) - msg.angle_min) / msg.angle_increment
        )
        center %= size
        half = int(math.radians(half_deg) / msg.angle_increment)
        best = float("inf")
        for offset in range(-half, half + 1):
            value = msg.ranges[(center + offset) % size]
            if math.isfinite(value) and value >= msg.range_min:
                if value < best:
                    best = value
        return best

    def obstacle_approaching(self) -> bool:
        """True when something external is closing on the robot quickly.

        Comparing the minimum LiDAR range over a short window separates a
        moving cart (range shrinking faster than the robot could produce)
        from a shelf the robot is simply driving towards.  Stopping early
        keeps the robot out of the cart's path instead of being pushed and
        possibly tipped over.
        """
        if not self.lidar_stop_enabled or len(self.scan_history) < 4:
            return False
        if time.monotonic() < self.no_pause_until:
            return False
        # Rotating in place sweeps the scan past shelves, which looks like a
        # very fast "approach" even though nothing is moving.  Only trust the
        # detector while the robot is driving roughly straight.
        if abs(self.odom_yaw_rate) > 0.4:
            return False
        now, current = self.scan_history[-1]
        # Below ~0.45 m the reading is a static shelf the robot is already
        # against; noise there must not be read as an approaching object.
        if (
            not math.isfinite(current)
            or current < 0.45
            or current > self.approach_detect_range
        ):
            return False
        reference = None
        reference_time = None
        for stamp, value in self.scan_history:
            if now - stamp <= 0.7:
                reference = value
                reference_time = stamp
                break
        if reference is None or not math.isfinite(reference):
            return False
        span = max(0.15, now - reference_time)
        closing_speed = (current - reference) / span
        own_speed = max(0.0, self.odom_speed)
        self.last_approach = (current, closing_speed, own_speed, self.odom_yaw_rate)
        if reference - current < 0.20:
            return False
        return closing_speed < -(own_speed + 0.35)

    def dodge_command(self):
        """Velocity command that steers *around* the nearest obstacle.

        The LiDAR is the only source of truth.  The robot compares the free
        space on its left and right and arcs forward through the wider gap,
        then hands control back to Nav2.  It only reverses when both sides are
        blocked, which keeps the behaviour as a real detour instead of a stop.
        """
        msg = self.last_scan
        if msg is None or not msg.ranges:
            return None
        size = len(msg.ranges)
        increment = msg.angle_increment
        if increment <= 0.0:
            return None

        def sector_min(center_deg, half_deg=25.0):
            center = int((math.radians(center_deg) - msg.angle_min) / increment)
            half = int(math.radians(half_deg) / increment)
            low = max(0, center - half)
            high = min(size, center + half + 1)
            best = float("inf")
            for value in msg.ranges[low:high]:
                if math.isfinite(value) and value >= msg.range_min:
                    if value < best:
                        best = value
            return best

        forward = sector_min(0.0)
        left = sector_min(75.0)
        right = sector_min(-75.0)
        self.last_dodge = (forward, left, right)
        if left >= right and left >= self.dodge_clearance:
            return (self.dodge_speed, self.dodge_turn_rate)
        if right >= self.dodge_clearance:
            return (self.dodge_speed, -self.dodge_turn_rate)
        if forward >= self.dodge_clearance:
            # Both sides tight but ahead is free: keep going straight.
            return (self.dodge_speed, 0.0)
        # Boxed in: back away from the obstacle.
        return (-self.dodge_speed, 0.0)

    def request_relocalization(self) -> bool:
        now = time.monotonic()
        if now - self.last_relocalize < self.relocalize_cooldown:
            return False
        self.last_relocalize = now
        self.relocalize_count += 1
        self.nav2.cancel()
        self.stop_velocity()
        # Never run global AMCL reinitialization here: the warehouse shelves
        # repeat, so global localization can jump to a different aisle.  We
        # only clear the costmaps and let the LiDAR scan matching recover the
        # pose.
        self.node.clear_costmaps()
        return True

    def note_progress(self) -> None:
        if self.robot_xy is None:
            return
        if self.last_progress_xy is None:
            self.last_progress_xy = self.robot_xy
            self.last_progress_time = time.monotonic()
            return
        if math.hypot(
            self.robot_xy[0] - self.last_progress_xy[0],
            self.robot_xy[1] - self.last_progress_xy[1],
        ) > 0.15:
            self.last_progress_xy = self.robot_xy
            self.last_progress_time = time.monotonic()

    def reset_progress(self) -> None:
        self.last_progress_xy = self.robot_xy
        self.last_progress_time = time.monotonic()

    def is_stuck(self) -> bool:
        return (
            self.last_progress_time > 0.0
            and time.monotonic() - self.last_progress_time > self.stuck_timeout
        )

    def map_contains(self, x: float, y: float) -> bool:
        """Return True when ``(x, y)`` is a known free cell of the static map."""
        if self.map_data is None or self.map_width <= 0:
            return -7.5 <= x <= 7.5 and -11.0 <= y <= 11.0
        origin_x, origin_y = self.map_origin
        mx = int((x - origin_x) / self.map_resolution)
        my = int((y - origin_y) / self.map_resolution)
        if mx < 0 or my < 0 or mx >= self.map_width or my >= self.map_height:
            return False
        index = my * self.map_width + mx
        if index >= len(self.map_data):
            return False
        value = int(self.map_data[index])
        # -1 is unknown, 100 is occupied.  Only free/partially-free cells are
        # plausible robot poses.
        return 0 <= value < 90

    def update_pose_baseline(self) -> None:
        """Record the current pose as the new trusted anchor for validation."""
        if self.robot_xy is None:
            return
        self.anchor_xy = self.robot_xy
        self.anchor_yaw = self.robot_yaw
        self.anchor_odom_xy = self.odom_xy
        self.anchor_odom_yaw = self.odom_yaw
        if self.odom_xy is not None:
            self.odom_offset_ref = (
                self.robot_xy[0] - self.odom_xy[0],
                self.robot_xy[1] - self.odom_xy[1],
            )
        else:
            self.odom_offset_ref = None

    def predicted_pose(self):
        """Dead-reckon the anchor with wheel odometry (short-term reference)."""
        if self.anchor_xy is None:
            return None
        if self.odom_xy is None or self.anchor_odom_xy is None:
            return (self.anchor_xy[0], self.anchor_xy[1], self.anchor_yaw)
        dx = self.odom_xy[0] - self.anchor_odom_xy[0]
        dy = self.odom_xy[1] - self.anchor_odom_xy[1]
        # At the anchor the map and odom frames differ by a fixed rotation.
        frame_yaw = _angle_difference(self.anchor_yaw, self.anchor_odom_yaw)
        c, s = math.cos(frame_yaw), math.sin(frame_yaw)
        dyaw = _angle_difference(self.odom_yaw, self.anchor_odom_yaw)
        return (
            self.anchor_xy[0] + c * dx - s * dy,
            self.anchor_xy[1] + s * dx + c * dy,
            self.anchor_yaw + dyaw,
        )

    def pose_prediction_error(self) -> float:
        """Distance between AMCL and the odometry-dead-reckoned anchor."""
        predicted = self.predicted_pose()
        if predicted is None or self.robot_xy is None:
            return 0.0
        return math.hypot(
            self.robot_xy[0] - predicted[0],
            self.robot_xy[1] - predicted[1],
        )

    def local_pose_search(self, msg, center_pose):
        """Best scan/map alignment within a small window around ``center_pose``.

        After a cart shove the wheel encoders skid, so the dead-reckoned pose
        is only approximately right and AMCL global localisation is ambiguous
        in the repeated shelf rows.  Searching the immediate neighbourhood is
        both cheaper and safer than a global search: the robot cannot have
        moved more than a couple of metres during a push, and staying near the
        prediction removes the aliasing that a global search suffers from.

        Returns ``(pose, score)`` or ``None``.  ``score`` is the fraction of
        beams whose endpoint lands on a mapped obstacle.
        """
        if msg is None or self.map_obstacle_distance is None:
            return None
        x0, y0, yaw0 = center_pose
        height, width = self.map_obstacle_distance.shape
        origin_x, origin_y = self.map_origin
        resolution = self.map_resolution
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        if ranges.size == 0:
            return None
        stride = max(1, ranges.size // 180)
        index = np.arange(0, ranges.size, stride)
        values = ranges[index]
        max_range = min(float(msg.range_max), self.scan_match_range)
        keep = (
            np.isfinite(values)
            & (values >= float(msg.range_min) + 0.02)
            & (values <= max_range)
        )
        index = index[keep]
        values = values[keep]
        if index.size < 40:
            return None
        angles = msg.angle_min + index * msg.angle_increment
        local_x = values * np.cos(angles)
        local_y = values * np.sin(angles)

        radius = self.pose_search_radius
        step = self.pose_search_step
        yaw_span = self.pose_search_yaw
        yaw_step = self.pose_search_yaw_step
        best_pose = None
        best_score = -1.0
        offsets = np.arange(-radius, radius + 1e-6, step)
        yaws = np.arange(-yaw_span, yaw_span + 1e-6, yaw_step)
        for dx in offsets:
            for dy in offsets:
                for dyaw in yaws:
                    yaw = yaw0 + float(dyaw)
                    c, s = math.cos(yaw), math.sin(yaw)
                    mx = x0 + dx + c * local_x - s * local_y
                    my = y0 + dy + s * local_x + c * local_y
                    ix = ((mx - origin_x) / resolution).astype(np.int32)
                    iy = ((my - origin_y) / resolution).astype(np.int32)
                    valid = (
                        (ix >= 0) & (iy >= 0) & (ix < width) & (iy < height)
                    )
                    inside = int(valid.sum())
                    if inside < 40:
                        continue
                    distance = self.map_obstacle_distance[iy[valid], ix[valid]]
                    score = float(
                        (distance <= self.scan_match_max_distance).sum()
                    ) / float(inside)
                    # Small penalty for moving away from the prediction, so
                    # equally good alignments stay close to odometry.
                    score -= 0.02 * math.hypot(float(dx), float(dy))
                    if score > best_score:
                        best_score = score
                        best_pose = (x0 + float(dx), y0 + float(dy), yaw)
        if best_pose is None:
            return None
        return best_pose, best_score

    def refine_pose(self, msg, initial_pose, iterations=12, max_points=220):
        """Scan matching by Gauss-Newton on the obstacle distance field.

        This is the SLAM-style course correction: every scan endpoint is
        pulled towards the nearest mapped obstacle, so a pose that is a few
        decimetres or radians off after a push snaps back onto the map without
        a particle filter and without a 360 sweep.  Points far from the map
        (carts, free space, max-range beams) are down-weighted so dynamic
        obstacles do not drag the estimate.

        Returns ``(pose, score)`` or ``None``.
        """
        if msg is None or self.map_obstacle_distance is None:
            return None
        distance = self.map_obstacle_distance
        grad_x = self.map_distance_grad_x
        grad_y = self.map_distance_grad_y
        if grad_x is None or grad_y is None:
            return None
        height, width = distance.shape
        origin_x, origin_y = self.map_origin
        resolution = self.map_resolution
        x, y, yaw = initial_pose

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        if ranges.size == 0:
            return None
        stride = max(1, ranges.size // max_points)
        index = np.arange(0, ranges.size, stride)
        values = ranges[index]
        max_range = min(float(msg.range_max), self.scan_match_range)
        keep = (
            np.isfinite(values)
            & (values >= float(msg.range_min) + 0.02)
            & (values <= max_range)
        )
        index = index[keep]
        values = values[keep]
        if index.size < 40:
            return None
        angles = msg.angle_min + index * msg.angle_increment
        local_x = values * np.cos(angles)
        local_y = values * np.sin(angles)

        def project(px, py, pyaw):
            c, s = math.cos(pyaw), math.sin(pyaw)
            mx = px + c * local_x - s * local_y
            my = py + s * local_x + c * local_y
            ix = ((mx - origin_x) / resolution).astype(np.int32)
            iy = ((my - origin_y) / resolution).astype(np.int32)
            valid = (ix >= 0) & (iy >= 0) & (ix < width) & (iy < height)
            return mx, my, ix, iy, valid

        for _ in range(iterations):
            mx, my, ix, iy, valid = project(x, y, yaw)
            if int(valid.sum()) < 40:
                break
            d = distance[iy[valid], ix[valid]].astype(np.float32)
            gx = grad_x[iy[valid], ix[valid]]
            gy = grad_y[iy[valid], ix[valid]]
            rel_x = mx[valid] - x
            rel_y = my[valid] - y
            # Only endpoints that already sit on mapped geometry carry pose
            # information; free-space and occluded beams are down-weighted.
            weight = np.where(d < 0.60, 1.0 / (1.0 + d), 0.0).astype(np.float32)
            if float(weight.sum()) < 20.0:
                break
            jac = np.stack(
                [
                    gx,
                    gy,
                    gx * (-rel_y) + gy * rel_x,
                ],
                axis=1,
            )
            weighted = jac * weight[:, None]
            normal = weighted.T @ jac
            normal += np.diag([1e-3, 1e-3, 1e-3])
            rhs = weighted.T @ d
            try:
                delta = np.linalg.solve(normal, -rhs)
            except np.linalg.LinAlgError:
                break
            step = float(math.hypot(delta[0], delta[1]))
            if step > 0.20:
                delta *= 0.20 / step
            delta[2] = max(-0.12, min(0.12, float(delta[2])))
            x += float(delta[0])
            y += float(delta[1])
            yaw += float(delta[2])
            if abs(delta[0]) + abs(delta[1]) + abs(delta[2]) < 1e-3:
                break

        mx, my, ix, iy, valid = project(x, y, yaw)
        if int(valid.sum()) < 40:
            return None
        d = distance[iy[valid], ix[valid]]
        score = float((d <= self.scan_match_max_distance).mean())
        return (x, y, yaw), score

    def multi_start_refine(self, msg, center_pose):
        """Best scan-matching result from several seeds near ``center_pose``.

        Seeds cover the displacement a cart push can produce (up to ~1 m and
        ~0.6 rad).  Each seed converges independently, so a symmetric shelf row
        cannot trap every hypothesis in the same wrong minimum.
        """
        if center_pose is None:
            return None
        x, y, yaw = center_pose
        seeds = [(x, y, yaw)]
        for dx, dy in ((0.6, 0.0), (-0.6, 0.0), (0.0, 0.6), (0.0, -0.6)):
            seeds.append((x + dx, y + dy, yaw))
        for dyaw in (0.35, -0.35, 0.7, -0.7):
            seeds.append((x, y, yaw + dyaw))
        best = None
        for seed in seeds:
            if not self.map_contains(seed[0], seed[1]):
                continue
            refined = self.refine_pose(msg, seed)
            if refined is None:
                continue
            if best is None or refined[1] > best[1]:
                best = refined
        return best

    def scan_map_metrics(self, msg, pose=None):
        """Return ``(ratio, inliers, inside, total, through, through_ratio)``.

        ``ratio`` is the fraction of in-map beams that end near a mapped
        obstacle.  A nearby dynamic obstacle depresses it, so it is only a
        diagnostic in through-wall mode.

        ``through`` counts beams whose ray crosses a mapped occupied cell
        before the measured endpoint.  A moving obstacle can only make a beam
        stop earlier (occlusion); it cannot make a beam pass through a mapped
        wall.  ``through_ratio`` is therefore the pose-validity signal that is
        insensitive to dynamic obstacles.  ``None`` means there is not enough
        usable data to judge.  ``pose`` is ``(x, y, yaw)`` and defaults to the
        current AMCL pose; passing a candidate pose lets us test a hypothesis
        before publishing it.
        """
        if not self.scan_match_enabled or msg is None:
            return None
        if self.map_grid is None or self.map_obstacle_distance is None:
            return None
        if pose is None:
            if self.robot_xy is None:
                return None
            x, y = self.robot_xy
            yaw = self.robot_yaw
        else:
            x, y, yaw = pose

        now = time.monotonic()
        key = (id(msg), round(x, 2), round(y, 2), round(yaw, 2))
        if (
            key == self._scan_metrics_cache_key
            and now - self._scan_metrics_cache_time < 0.30
        ):
            return self._scan_metrics_cache

        c = math.cos(yaw)
        s = math.sin(yaw)
        origin_x, origin_y = self.map_origin
        resolution = self.map_resolution
        height, width = self.map_obstacle_distance.shape
        max_range = min(float(msg.range_max), self.scan_match_range)
        min_range = float(msg.range_min) + 0.02
        footprint = 0.30
        end_margin = 0.30
        total = 0
        inside = 0
        inliers = 0
        through = 0
        for index in range(0, len(msg.ranges), 3):
            r = float(msg.ranges[index])
            if not math.isfinite(r) or r < min_range or r > max_range:
                continue
            angle = msg.angle_min + index * msg.angle_increment
            lx = r * math.cos(angle)
            ly = r * math.sin(angle)
            mx = x + c * lx - s * ly
            my = y + s * lx + c * ly
            ix = int((mx - origin_x) / resolution)
            iy = int((my - origin_y) / resolution)
            total += 1
            if ix < 0 or iy < 0 or ix >= width or iy >= height:
                continue
            inside += 1
            if int(self.map_grid[iy, ix]) < 0:
                pass
            elif (
                float(self.map_obstacle_distance[iy, ix])
                <= self.scan_match_max_distance
            ):
                inliers += 1

            # Walk the ray and look for a mapped obstacle *before* the
            # measured hit.  The robot footprint and the 30 cm before the
            # endpoint are excluded so a legitimate wall hit is not counted.
            ray_end = r - end_margin
            if ray_end <= footprint:
                continue
            if _ray_hits_occupied(
                self.map_grid,
                origin_x,
                origin_y,
                resolution,
                x,
                y,
                (mx - x) / r,
                (my - y) / r,
                footprint,
                ray_end,
            ):
                through += 1

        if inside < self.scan_match_min_beams:
            return None
        result = (
            inliers / float(inside),
            inliers,
            inside,
            total,
            through,
            through / float(inside),
        )
        self._scan_metrics_cache = result
        self._scan_metrics_cache_key = key
        self._scan_metrics_cache_time = now
        return result

    def scan_pose_ok(self, metrics) -> bool:
        """True when the scan is consistent with the map at this pose.

        In through-wall mode a dynamic obstacle may occlude many beams, so the
        inlier ratio is only required as a weak sanity floor.  The decisive
        test is that rays do not routinely pass through mapped geometry.
        """
        if metrics is None:
            return False
        ratio, inliers, inside, total, through, through_ratio = metrics
        if self.scan_match_mode == "inliers":
            return ratio >= self.scan_match_valid_threshold
        if ratio < self.scan_collapse_ratio:
            return False
        if through_ratio > self.scan_wall_valid_threshold:
            return False
        if ratio < self.scan_match_valid_floor and inliers < self.scan_min_inliers:
            return False
        return True

    def scan_mismatch(self, metrics) -> bool:
        """True when the scan contradicts the static map at this pose.

        A single criterion is not enough.  A nearby cart (or a pallet the
        robot is standing next to) lowers the inlier ratio without making any
        ray cross a wall, while a wrong particle-filter hypothesis makes many
        rays pass through mapped geometry.  Only the combination is treated as
        a real mismatch, so a graze against a shelf does not force a 360
        degree relocalisation.
        """
        if metrics is None:
            return False
        ratio, inliers, inside, total, through, through_ratio = metrics
        if self.scan_match_mode == "inliers":
            return ratio < self.scan_match_threshold
        # Severe collapse means the endpoints barely touch mapped geometry at
        # all (a pushed/rotated robot); carts only depress the ratio to about
        # 0.35-0.45, so this is a safe additional trigger.
        if ratio < self.scan_collapse_ratio:
            return True
        if through_ratio >= self.scan_wall_mismatch_threshold:
            return True
        return (
            through_ratio >= self.scan_wall_soft_threshold
            and ratio < self.scan_match_threshold
        )

    def amcl_valid(self) -> bool:
        if self.robot_xy is None or self.amcl_cov_xy is None:
            return False
        if not (
            math.isfinite(self.amcl_cov_xy)
            and math.isfinite(self.amcl_cov_yaw or 0.0)
        ):
            return False
        x, y = self.robot_xy
        if not self.map_contains(x, y):
            return False
        if math.sqrt(self.amcl_cov_xy) > 0.90:
            return False
        if self.amcl_cov_yaw is not None and math.sqrt(self.amcl_cov_yaw) > 0.80:
            return False
        predicted = self.predicted_pose()
        if predicted is not None and self.recovery_position_tolerance > 0.0:
            # A symmetric shelf row can produce a low-covariance pose that is
            # several metres away from the odometry prediction.  Reject it.
            error = math.hypot(x - predicted[0], y - predicted[1])
            if error > self.recovery_position_tolerance:
                return False
        if self.scan_match_enabled:
            if not self.scan_pose_ok(self.scan_map_metrics(self.last_scan)):
                return False
        return True

    def request_pose_recovery(
        self, reason: str, rescan: bool = False, new_event: bool = True
    ) -> bool:
        now = time.monotonic()
        if now < self.recovery_locked_until:
            return False
        if now - self.last_pose_recovery < self.relocalize_cooldown:
            return False
        self.last_pose_recovery = now
        self.recovery_locked_until = now + self.recovery_lock
        self.recovery_attempts = 0
        if new_event:
            self.recovery_cycles = 0
            self.recovery_hold = False
        self.relocalize_pending = True
        if rescan:
            # A push can leave AMCL with a stale/wrong scan match.  Do a real
            # full 360-degree turn (tracked with odometry) so every direction
            # of the static map is observed before the pose is trusted.
            self.rescan_active = True
            self.rescan_started = now
            self.rescan_accumulated = 0.0
            self.rescan_last_odom_yaw = self.odom_yaw
            self.rescan_until = now + self.rescan_duration * 1.6
            self.relocalize_until = self.rescan_until + 1.0
            self.node.get_logger().warning(
                "[MISSAO] Revarredura LiDAR: giro completo de 360 graus "
                "(%.1f s nominais)." % self.rescan_duration
            )
        else:
            self.rescan_active = False
            self.relocalize_until = now + 2.0
        self.nav2.cancel()
        self.stop_velocity()
        self.node.clear_costmaps()
        self.node.reinitialize_global_localization()
        self.node.get_logger().warning(
            "[MISSAO] Recuperacao de pose: %s (aguardando AMCL global)." % reason
        )
        return True

    def handle_pose_recovery(self) -> bool:
        """Advance the central recovery state machine.

        Returns True while the behaviour tree must stay paused.  A pose is
        only accepted when AMCL, the static map and the latest LiDAR scan all
        agree.  The anchor+odometry hypothesis is tested against the scan
        *before* it is published, so the robot cannot be teleported by an
        unvalidated fallback.
        """
        if self.recovery_hold:
            now = time.monotonic()
            if now - self.scan_match_last_log > 5.0:
                self.scan_match_last_log = now
                self.node.get_logger().error(
                    "[MISSAO] Pose nao validada (scan vs mapa); robo parado."
                )
            return True
        if not self.relocalize_pending:
            return False
        now = time.monotonic()

        if self.rescan_active:
            elapsed = now - self.rescan_started
            if self.odom_xy is not None:
                delta = abs(
                    _angle_difference(self.odom_yaw, self.rescan_last_odom_yaw)
                )
                if 0.0 < delta < 0.35:
                    self.rescan_accumulated += delta
                self.rescan_last_odom_yaw = self.odom_yaw
            full_turn = 2.0 * math.pi - 0.15
            if self.rescan_accumulated < full_turn and now < self.rescan_until:
                # Real in-place full turn, measured with wheel odometry.
                self.send_velocity(0.0, self.rescan_speed)
                return True
            self.stop_velocity()
            self.rescan_active = False
            self.node.clear_costmaps()
            self.relocalize_until = now + 1.0
            self.node.get_logger().info(
                "[MISSAO] Revarredura 360 concluida: %.0f graus em %.1f s; "
                "validando a pose."
                % (math.degrees(self.rescan_accumulated), elapsed)
            )
            return True

        if now < self.relocalize_until:
            return True

        if self.amcl_valid():
            self.relocalize_pending = False
            self.update_pose_baseline()
            self.recovery_locked_until = now + self.recovery_lock
            self.recovery_attempts = 0
            self.recovery_cycles = 0
            self.recovery_resume_pending = True
            self.node.get_logger().info(
                "[MISSAO] Pose validada por AMCL + scan/mapa; retomando."
            )
            return False

        # Try the last confirmed anchor dead-reckoned with odometry, but only
        # publish it if the LiDAR at that candidate pose also matches the map.
        predicted = self.predicted_pose()
        candidate_ok = False
        candidate_ratio = None
        candidate_through = None
        candidate_pose = predicted
        if predicted is not None:
            metrics = self.scan_map_metrics(self.last_scan, predicted)
            if metrics is not None:
                candidate_ratio = metrics[0]
                candidate_through = metrics[5]
                candidate_ok = (
                    self.scan_pose_ok(metrics)
                    and self.map_contains(predicted[0], predicted[1])
                )
        if not candidate_ok and predicted is not None:
            # The push may have exceeded what the encoders saw.  Run a
            # multi-start distance-field scan matching around the prediction;
            # this is the SLAM-style course correction and avoids both the
            # slow grid search and AMCL's symmetric-shelf ambiguity.
            found = self.multi_start_refine(self.last_scan, predicted)
            if found is not None and found[1] >= self.pose_search_min_score:
                pose, score = found
                if self.map_contains(pose[0], pose[1]):
                    metrics = self.scan_map_metrics(self.last_scan, pose)
                    if metrics is not None and self.scan_pose_ok(metrics):
                        candidate_ok = True
                        candidate_pose = pose
                        candidate_ratio = metrics[0]
                        candidate_through = metrics[5]
                        self.node.get_logger().warning(
                            "[MISSAO] Busca local LiDAR encontrou pose "
                            "(%.2f, %.2f, %.2f) com %.0f%% de alinhamento "
                            "(%.0f%% inliers, %.0f%% atraves de parede)."
                            % (
                                pose[0],
                                pose[1],
                                pose[2],
                                100.0 * score,
                                100.0 * candidate_ratio,
                                100.0 * candidate_through,
                            )
                        )
        if candidate_ok and self.recovery_attempts < self.max_recovery_attempts:
            px, py, pyaw = candidate_pose
            self.node._publish_initial_pose(
                px, py, pyaw, cov_xy=0.40, cov_yaw=0.20
            )
            self.relocalize_pending = True
            self.relocalize_until = now + 1.2
            self.recovery_attempts += 1
            self.node.get_logger().warning(
                "[MISSAO] Candidato confere com o scan "
                "(%.0f%% inliers, %.0f%% atraves de parede); revalidando."
                % (100.0 * candidate_ratio, 100.0 * candidate_through)
            )
            return True
        if candidate_ok:
            self.node.get_logger().warning(
                "[MISSAO] Candidato confere com o scan, mas "
                "AMCL nao o adotou; iniciando novo ciclo."
            )
        elif candidate_ratio is not None:
            self.node.get_logger().warning(
                "[MISSAO] Ancora + odometria NAO confere com o scan "
                "(%.0f%% inliers, %.0f%% atraves de parede); candidato "
                "descartado." % (100.0 * candidate_ratio, 100.0 * candidate_through)
            )
        else:
            self.node.get_logger().warning(
                "[MISSAO] Sem scan suficiente para validar a ancora; "
                "candidato descartado."
            )

        # No validated hypothesis.  Start a fresh global search cycle, bounded.
        self.recovery_cycles += 1
        if self.recovery_cycles <= self.max_recovery_cycles:
            self.recovery_locked_until = 0.0
            self.last_pose_recovery = 0.0
            self.relocalize_pending = False
            self.recovery_attempts = 0
            started = self.request_pose_recovery(
                "scan ainda nao confere com o mapa (ciclo %d/%d)"
                % (self.recovery_cycles, self.max_recovery_cycles),
                rescan=True,
                new_event=False,
            )
            if not started:
                self.relocalize_pending = True
                self.relocalize_until = now + 1.0
                self.rescan_active = False
                self.node.reinitialize_global_localization()
            return True

        # Safe failure: hold the mission.  Driving with an unvalidated pose is
        # worse than stopping.
        self.stop_velocity()
        self.relocalize_pending = False
        self.rescan_active = False
        self.recovery_resume_pending = False
        self.recovery_hold = True
        self.node.get_logger().error(
            "[MISSAO] Nao foi possivel validar a pose LiDAR/mapa apos %d "
            "ciclos. Robo parado para nao navegar com localizacao errada."
            % self.max_recovery_cycles
        )
        return True

    def events_since(self, since: float, name: Optional[str] = None, **filters):
        for event in self.events:
            if event.get("_monotonic", 0.0) < since - 1e-6:
                continue
            if name is not None and event.get("event") != name:
                continue
            if all(event.get(key) == value for key, value in filters.items()):
                yield event

    def has_event(self, since: float, name: str, **filters) -> bool:
        return any(self.events_since(since, name, **filters))

    def latest_event(self, since: float, name: str, **filters):
        found = None
        for event in self.events_since(since, name, **filters):
            found = event
        return found

    def reset_runtime(self) -> None:
        self.completed.clear()
        self.started = False
        self.finished = False
        self.dynamic_seen = False
        self.dynamic_pending = False
        self.initial_plan_accepted = False
        self.dynamic_plan_accepted = False
        self.replan_acknowledged = False
        self.plan = []
        self.nav2.cancel()


class TaskPlannerNode(Node):
    def __init__(self):
        super().__init__("warehouse_task_planner")

        # Nav2 and Gazebo use simulation time.  Declaring the standard
        # parameter here makes node.get_clock() follow /clock, so goal stamps
        # are compatible with the map->odom transform published by AMCL.
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)

        self.declare_parameter("robot_name", "student_robot")
        self.declare_parameter("auto_start", True)
        self.declare_parameter("tick_rate", 10.0)
        self.declare_parameter("startup_delay_sec", 1.0)
        self.declare_parameter("nav2_start_timeout_sec", 30.0)
        self.declare_parameter("navigate_timeout_sec", 90.0)
        self.declare_parameter("complete_timeout_sec", 10.0)
        self.declare_parameter("plan_timeout_sec", 10.0)
        self.declare_parameter("arrival_grace_sec", 3.0)
        self.declare_parameter("max_navigation_retries", 3)
        self.declare_parameter("max_plan_retries", 3)
        self.declare_parameter("require_nav2", True)
        self.declare_parameter("planning_strategy", "nearest")
        self.declare_parameter("nav2_action", "navigate_to_pose")
        self.declare_parameter("station_yaws", "{}")
        self.declare_parameter(
            "station_goal_offsets", '{"PACK_A": [0.0, -0.30]}'
        )
        self.declare_parameter("lidar_stop_enabled", True)
        self.declare_parameter("lidar_stop_distance", 0.45)
        self.declare_parameter("approach_detect_range_m", 2.0)
        self.declare_parameter("cart_memory_clearance_m", 0.60)
        self.declare_parameter("body_radius_m", 0.25)
        self.declare_parameter("dodge_clearance_m", 0.85)
        self.declare_parameter("dodge_time_sec", 1.8)
        self.declare_parameter("dodge_speed", 0.27)
        self.declare_parameter("dodge_turn_rate", 0.90)
        self.declare_parameter("relocalize_cooldown_sec", 8.0)
        self.declare_parameter("stuck_timeout_sec", 8.0)
        self.declare_parameter("backup_time_sec", 2.0)
        self.declare_parameter("backup_speed", -0.18)
        self.declare_parameter("odom_divergence_threshold_m", 1.2)
        self.declare_parameter("recovery_position_tolerance_m", 2.0)
        self.declare_parameter("recovery_lock_sec", 10.0)
        self.declare_parameter("pose_search_radius_m", 1.2)
        self.declare_parameter("pose_search_step_m", 0.2)
        self.declare_parameter("pose_search_yaw_rad", 0.5)
        self.declare_parameter("pose_search_yaw_step_rad", 0.125)
        self.declare_parameter("pose_search_min_score", 0.55)
        self.declare_parameter("course_correct_min_m", 0.30)
        self.declare_parameter("course_correct_min_yaw_rad", 0.15)
        self.declare_parameter("max_recovery_attempts", 3)
        self.declare_parameter("max_recovery_cycles", 3)
        self.declare_parameter("rescan_speed", 1.2)
        self.declare_parameter("rescan_duration_sec", 0.0)
        self.declare_parameter("rescan_min_duration_sec", 1.5)
        self.declare_parameter("scan_match_enabled", True)
        self.declare_parameter("scan_match_mode", "through_wall")
        self.declare_parameter("scan_match_period_sec", 0.5)
        self.declare_parameter("scan_match_threshold", 0.45)
        self.declare_parameter("scan_match_valid_threshold", 0.55)
        self.declare_parameter("scan_wall_mismatch_threshold", 0.50)
        self.declare_parameter("scan_wall_soft_threshold", 0.30)
        self.declare_parameter("scan_collapse_ratio", 0.20)
        self.declare_parameter("scan_wall_valid_threshold", 0.35)
        self.declare_parameter("scan_match_valid_floor", 0.15)
        self.declare_parameter("scan_min_inliers", 40)
        self.declare_parameter("scan_match_max_distance_m", 0.30)
        self.declare_parameter("scan_match_min_beams", 80)
        self.declare_parameter("scan_match_consecutive", 6)
        self.declare_parameter("scan_match_range_m", 10.0)

        self.robot_name = str(self.get_parameter("robot_name").value)
        self.node_start = time.monotonic()
        self.ctx = MissionContext(self)

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.command_pub = self.create_publisher(String, "/challenge04/commands", 50)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.cart_memory_pub = self.create_publisher(
            PointCloud2, "/cart_memory", 1
        )
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.create_subscription(String, "/challenge04/mission", self._mission_cb, latched)
        self.create_subscription(String, "/challenge04/events", self._event_cb, 100)
        self.create_subscription(String, "/challenge04/score", self._score_cb, 10)
        scan_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        amcl_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._amcl_pose_cb, amcl_qos
        )
        self.create_subscription(LaserScan, "/scan", self._scan_cb, scan_qos)
        self.create_subscription(Imu, "/imu", self._imu_cb, scan_qos)
        self._last_imu_log = 0.0
        self.create_subscription(Odometry, "/odom", self._odom_cb, 20)
        self.create_subscription(OccupancyGrid, "/map", self._map_cb, latched)

        self.start_client = self.create_client(Trigger, "/challenge04/start")
        self.get_mission_client = self.create_client(Trigger, "/challenge04/get_mission")
        self.get_score_client = self.create_client(Trigger, "/challenge04/get_score")
        self.local_clear_client = self.create_client(
            ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap"
        )
        self.global_clear_client = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap"
        )
        self.reinit_client = self.create_client(Empty, "/reinitialize_global_localization")

        self.get_logger().info(
            "Planejador iniciado (robot_name=%s, auto_start=%s)"
            % (self.robot_name, self.ctx.auto_start)
        )

    # ------------------------------------------------------------------
    # ROS callbacks
    # ------------------------------------------------------------------
    def _mission_cb(self, msg: String):
        try:
            mission = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning("Missao JSON invalida: %s" % exc)
            return
        self.ctx.mission = mission
        self.ctx.completed |= set(mission.get("completed_tasks") or [])
        if mission.get("phase") == "DYNAMIC" and not self.ctx.dynamic_seen:
            self.get_logger().info("Missao dinamica recebida (mission topic).")
            self.ctx.dynamic_seen = True
            self.ctx.dynamic_pending = True

    def _event_cb(self, msg: String):
        try:
            event = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning("Evento JSON invalido: %s" % exc)
            return
        event["_monotonic"] = time.monotonic()
        self.ctx.events.append(event)
        if len(self.ctx.events) > 2000:
            del self.ctx.events[:1000]

        name = event.get("event")
        if name == "STARTED":
            self.ctx.started = True
        elif name == "ARRIVED":
            station = event.get("station")
            self.get_logger().info(
                "[MISSAO] Evento ARRIVED do avaliador: estacao=%s distancia=%.2f m"
                % (station, float(event.get("distance_m", 0.0)))
            )
            # ARRIVED is used only to confirm the task, never to reset or
            # correct the pose: it is derived from the Gazebo ground truth and
            # navigation must stay LiDAR/odometry-based.
        elif name == "TASK_COMPLETED":
            task_id = event.get("task_id")
            if task_id:
                self.ctx.completed.add(task_id)
                self.get_logger().info(
                    "[MISSAO] Evento TASK_COMPLETED do avaliador: %s" % task_id
                )
        elif name == "DYNAMIC_CHANGE":
            self.get_logger().info(
                "Evento dinamico: estacao bloqueada=%s. Replanejando..."
                % event.get("blocked_station")
            )
            # A new event invalidates any previous dynamic acknowledgement.
            self.ctx.dynamic_plan_accepted = False
            self.ctx.replan_acknowledged = False
            self.ctx.dynamic_seen = True
            self.ctx.dynamic_pending = True
        elif name == "RESET":
            self.get_logger().info("Avaliador reiniciado; estado local limpo.")
            self.ctx.reset_runtime()
        elif name == "FINISHED":
            self.ctx.finished = True
            self.get_logger().info("Avaliador finalizou a prova: %s" % event.get("score"))

    def _score_cb(self, msg: String):
        try:
            self.ctx.score = json.loads(msg.data)
        except Exception:
            return

    def _map_cb(self, msg: OccupancyGrid):
        self.ctx.map_data = list(msg.data)
        self.ctx.map_origin = (
            float(msg.info.origin.position.x),
            float(msg.info.origin.position.y),
        )
        self.ctx.map_resolution = float(msg.info.resolution)
        self.ctx.map_width = int(msg.info.width)
        self.ctx.map_height = int(msg.info.height)
        if self.ctx.map_width > 0 and self.ctx.map_height > 0:
            grid = np.asarray(msg.data, dtype=np.int8).reshape(
                self.ctx.map_height, self.ctx.map_width
            )
            obstacle = grid >= 65
            if distance_transform_edt is not None:
                cells = distance_transform_edt(~obstacle).astype(np.float32)
            else:  # pragma: no cover - only if scipy is missing
                cells = _bfs_distance(obstacle)
            self.ctx.map_grid = grid
            self.ctx.map_obstacle_distance = cells * self.ctx.map_resolution
            # Gradient of the distance field, in metres, for scan matching.
            grad_y, grad_x = np.gradient(
                self.ctx.map_obstacle_distance
            )
            self.ctx.map_distance_grad_x = grad_x.astype(np.float32)
            self.ctx.map_distance_grad_y = grad_y.astype(np.float32)
            self.get_logger().info(
                "Mapa recebido: %dx%d @ %.2f m; distancia ao obstaculo pronta."
                % (
                    self.ctx.map_width,
                    self.ctx.map_height,
                    self.ctx.map_resolution,
                )
            )

    def _odom_cb(self, msg: Odometry):
        pose = msg.pose.pose
        self.ctx.odom_xy = (float(pose.position.x), float(pose.position.y))
        self.ctx.odom_yaw = _quaternion_to_yaw(pose.orientation)
        # The diff-drive plugin does not always fill the twist, so derive the
        # speed from consecutive odometry positions instead.
        now = time.monotonic()
        if self.ctx.odom_speed_ref is not None:
            stamp, previous, previous_yaw = self.ctx.odom_speed_ref
            dt = now - stamp
            if dt > 0.02:
                travelled = math.hypot(
                    self.ctx.odom_xy[0] - previous[0],
                    self.ctx.odom_xy[1] - previous[1],
                )
                measured = travelled / dt
                # Low-pass filter: odometry is noisy at 50 Hz.
                self.ctx.odom_speed = 0.7 * self.ctx.odom_speed + 0.3 * measured
                turn = _angle_difference(self.ctx.odom_yaw, previous_yaw) / dt
                self.ctx.odom_yaw_rate = (
                    0.7 * self.ctx.odom_yaw_rate + 0.3 * turn
                )
        self.ctx.odom_speed_ref = (now, self.ctx.odom_xy, self.ctx.odom_yaw)
        if (
            self.ctx.odom_offset_ref is None
            and self.ctx.robot_xy is not None
        ):
            self.ctx.odom_offset_ref = (
                self.ctx.robot_xy[0] - self.ctx.odom_xy[0],
                self.ctx.robot_xy[1] - self.ctx.odom_xy[1],
            )

    def _amcl_pose_cb(self, msg: PoseWithCovarianceStamped):
        pose = msg.pose.pose
        now = time.monotonic()
        previous = self.ctx.last_amcl_xy
        previous_time = self.ctx.last_amcl_time
        self.ctx.robot_xy = (float(pose.position.x), float(pose.position.y))
        self.ctx.robot_yaw = _quaternion_to_yaw(pose.orientation)
        self.ctx.amcl_cov_xy = max(
            float(msg.pose.covariance[0]), float(msg.pose.covariance[7])
        )
        self.ctx.amcl_cov_yaw = float(msg.pose.covariance[35])
        self.ctx.note_progress()
        if not self.ctx.broad_initial_pose_sent:
            self.ctx.broad_initial_pose_sent = True
            self.ctx.suppress_amcl_jump_until = now + 4.0
            self.ctx.recovery_locked_until = now + 4.0
            # The robot is spawned in HOME, so this is the only place where the
            # initial pose is known a priori.  Everything after it is anchored
            # by validated recoveries / scan matching only.
            self.ctx.anchor_xy = (0.0, 0.0)
            self.ctx.anchor_yaw = 0.0
            self.ctx.anchor_odom_xy = self.ctx.odom_xy or (0.0, 0.0)
            self.ctx.anchor_odom_yaw = self.ctx.odom_yaw
            self.ctx.odom_offset_ref = None
            self._publish_initial_pose(0.0, 0.0, 0.0, cov_xy=0.5, cov_yaw=0.25)
            self.ctx.last_amcl_xy = self.ctx.robot_xy
            self.ctx.last_amcl_time = now
            return
        jump = 0.0
        if previous is not None and now - previous_time < 1.0:
            jump = math.hypot(
                self.ctx.robot_xy[0] - previous[0],
                self.ctx.robot_xy[1] - previous[1],
            )
        self.ctx.last_amcl_xy = self.ctx.robot_xy
        self.ctx.last_amcl_time = now
        if now < self.ctx.suppress_amcl_jump_until or self.ctx.relocalize_pending:
            return
        if now < self.ctx.recovery_locked_until:
            return
        if jump > 1.0:
            # A jump is not automatically a failure: AMCL may have just
            # corrected itself onto the right pose.  Accept it when the LiDAR
            # agrees with the new pose *and* odometry does not contradict it;
            # otherwise the particle filter landed somewhere implausible.
            metrics = self.ctx.scan_map_metrics(self.ctx.last_scan)
            prediction_ok = (
                self.ctx.pose_prediction_error()
                <= self.ctx.odom_divergence_threshold
            )
            if self.ctx.scan_pose_ok(metrics) and prediction_ok:
                self.ctx.update_pose_baseline()
                self.get_logger().info(
                    "[MISSAO] Salto AMCL de %.2f m aceito: scan/mapa confere "
                    "(%.0f%% inliers, %.0f%% atraves de parede)."
                    % (
                        jump,
                        100.0 * (metrics[0] if metrics else 0.0),
                        100.0 * (metrics[5] if metrics else 0.0),
                    )
                )
                return
            self.get_logger().warning(
                "[MISSAO] Salto de %.2f m rejeitado: scan=%s, "
                "erro_predicao=%.2f m, through=%.0f%%."
                % (
                    jump,
                    "ok" if self.ctx.scan_pose_ok(metrics) else "ruim",
                    self.ctx.pose_prediction_error(),
                    100.0 * (metrics[5] if metrics else 0.0),
                )
            )
            self.ctx.request_pose_recovery(
                "salto de %.2f m na pose AMCL" % jump, rescan=True
            )
        elif math.sqrt(self.ctx.amcl_cov_xy) > 0.90:
            # High covariance is only a problem when the scan confirms the
            # pose is actually wrong; otherwise AMCL will converge by itself.
            metrics = self.ctx.scan_map_metrics(self.ctx.last_scan)
            if not self.ctx.scan_pose_ok(metrics):
                self.ctx.request_pose_recovery("covariancia AMCL alta")
        elif self.ctx.pose_prediction_error() > self.ctx.odom_divergence_threshold:
            self.ctx.request_pose_recovery(
                "divergencia AMCL/odometria de %.2f m"
                % self.ctx.pose_prediction_error()
            )

    def _imu_cb(self, msg: Imu):
        """Keep the IMU stream alive as a diagnostic only.

        The IMU is part of the robot (and can be used for future fusion), but
        a single acceleration spike is not reliable evidence of a crash, so it
        no longer triggers any recovery action.  Mislocalisation is detected
        from the LiDAR against the static map.
        """
        a = msg.linear_acceleration
        magnitude = math.hypot(a.x, a.y)
        now = time.monotonic()
        if magnitude < 25.0:
            return
        if now - self._last_imu_log < 5.0:
            return
        self._last_imu_log = now
        self.get_logger().info(
            "[MISSAO] IMU: aceleracao horizontal alta (%.1f m/s^2), "
            "registrada apenas como diagnostico." % magnitude
        )

    def _scan_cb(self, msg: LaserScan):
        if not msg.ranges or msg.angle_increment <= 0.0:
            return
        half = int(math.radians(60.0) / msg.angle_increment)
        center = int((0.0 - msg.angle_min) / msg.angle_increment)
        lo = max(0, center - half)
        hi = min(len(msg.ranges), center + half + 1)
        best = float("inf")
        for value in msg.ranges[lo:hi]:
            if math.isfinite(value) and value >= msg.range_min:
                best = min(best, value)
        self.ctx.scan_min_front = best
        all_min = float("inf")
        for value in msg.ranges:
            if math.isfinite(value) and value >= msg.range_min:
                if value < all_min:
                    all_min = value
        now = time.monotonic()
        self.ctx.scan_min_all = all_min
        self.ctx.scan_history.append((now, best))
        while self.ctx.scan_history and now - self.ctx.scan_history[0][0] > 1.2:
            self.ctx.scan_history.popleft()
        self.ctx.last_scan = msg
        if now - getattr(self.ctx, "cart_memory_at", 0.0) >= 0.3:
            self.ctx.cart_memory_at = now
            self.ctx.remember_cart(msg)
        self._check_scan_map_consistency(msg)

    def _check_scan_map_consistency(self, msg: LaserScan) -> None:
        """Compare LiDAR endpoints against the static map.

        This is the only direct test of "does the current AMCL pose explain
        the LiDAR?".  It catches a confidently wrong particle filter (repeated
        shelf rows) that covariance and odometry checks miss.
        """
        ctx = self.ctx
        if not ctx.scan_match_enabled or not ctx.started:
            return
        if ctx.map_grid is None or ctx.map_obstacle_distance is None:
            return
        if ctx.robot_xy is None:
            return
        now = time.monotonic()
        if now - ctx.scan_match_checked_at < ctx.scan_match_period:
            return
        ctx.scan_match_checked_at = now
        if ctx.relocalize_pending:
            return
        if now < ctx.suppress_amcl_jump_until:
            return
        if now < ctx.recovery_locked_until:
            return

        metrics = ctx.scan_map_metrics(msg)
        if metrics is None:
            return
        ratio, inliers, inside, total, through, through_ratio = metrics
        ctx.scan_match_ratio = ratio
        ctx.scan_through_ratio = through_ratio

        # Continuous course correction (SLAM-style): when the scan does not
        # agree with the map, try to snap the pose onto the distance field
        # before deciding that a full 360 recovery is needed.  A push usually
        # leaves the robot a few decimetres/degrees off, which scan matching
        # fixes in milliseconds.
        if (
            ctx.scan_match_mode != "inliers"
            and (ratio < 0.60 or through_ratio > ctx.scan_wall_valid_threshold)
            and ctx.robot_xy is not None
        ):
            refined = ctx.refine_pose(
                msg, (ctx.robot_xy[0], ctx.robot_xy[1], ctx.robot_yaw)
            )
            if refined is not None:
                pose, score = refined
                moved = math.hypot(
                    pose[0] - ctx.robot_xy[0], pose[1] - ctx.robot_xy[1]
                )
                turned = abs(
                    _angle_difference(pose[2], ctx.robot_yaw)
                )
                improved = score >= max(0.55, ratio + 0.08)
                # Only intervene for a real push.  Publishing tiny yaw
                # corrections at 2 Hz fights the particle filter and makes the
                # AMCL yaw oscillate, which restarts navigation near stations.
                significant = (
                    moved >= ctx.course_correct_min_m
                    or turned >= ctx.course_correct_min_yaw
                )
                cooled = now - ctx.last_course_correct >= 2.0
                if improved and significant and cooled:
                    ctx.last_course_correct = now
                    self._publish_initial_pose(
                        pose[0], pose[1], pose[2], cov_xy=0.25, cov_yaw=0.10
                    )
                    ctx.suppress_amcl_jump_until = now + 2.0
                    ctx.update_pose_baseline()
                    ctx.scan_mismatch_count = 0
                    self.get_logger().info(
                        "[MISSAO] Correcao de curso por scan matching: "
                        "dx=%.2f m, dyaw=%.0f graus, alinhamento %.0f%% "
                        "(era %.0f%%)."
                        % (
                            moved,
                            math.degrees(turned),
                            100.0 * score,
                            100.0 * ratio,
                        )
                    )
                    return

        if ctx.scan_mismatch(metrics):
            ctx.scan_mismatch_count += 1
            if ctx.scan_mismatch_count == 1:
                self.get_logger().warning(
                    "[MISSAO] Scan/mapa inconsistente: %.0f%% de inliers, "
                    "%.0f%% dos raios atravessam parede (%d/%d)."
                    % (100.0 * ratio, 100.0 * through_ratio, through, inside)
                )
            if ctx.scan_mismatch_count >= ctx.scan_match_consecutive:
                ctx.scan_mismatch_count = 0
                ctx.request_pose_recovery(
                    "scan LiDAR atravessa o mapa (%.0f%% dos raios, %.0f%% inliers)"
                    % (100.0 * through_ratio, 100.0 * ratio),
                    rescan=True,
                )
        else:
            ctx.scan_mismatch_count = 0
        if now - ctx.scan_match_last_log > 5.0:
            ctx.scan_match_last_log = now
            self.get_logger().info(
                "[MISSAO] Qualidade scan/mapa: %.0f%% inliers, "
                "%.0f%% raios atraves de parede (%d/%d)."
                % (100.0 * ratio, 100.0 * through_ratio, through, inside)
            )

    def clear_costmaps(self) -> None:
        self.get_logger().warning("[MISSAO] Limpando os costmaps locais/globais.")
        for client in (self.local_clear_client, self.global_clear_client):
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())

    def reinitialize_global_localization(self) -> None:
        if self.reinit_client.service_is_ready():
            self.reinit_client.call_async(Empty.Request())
            self.get_logger().warning(
                "[MISSAO] /reinitialize_global_localization chamado apos impacto."
            )
        else:
            self.get_logger().warning(
                "[MISSAO] Servico de relocalizacao indisponivel."
            )
        self.clear_costmaps()

    def _publish_initial_pose(self, x, y, yaw, cov_xy=0.25, cov_yaw=0.10):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        qx, qy, qz, qw = _yaw_to_quaternion(yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = float(cov_xy)
        msg.pose.covariance[7] = float(cov_xy)
        msg.pose.covariance[35] = float(cov_yaw)
        self.initialpose_pub.publish(msg)

    # ------------------------------------------------------------------
    # Helpers used by the tree
    # ------------------------------------------------------------------
    def refresh_mission_async(self):
        if not self.get_mission_client.service_is_ready():
            return None
        return self.get_mission_client.call_async(Trigger.Request())

    def service_ready(self) -> bool:
        return (
            self.start_client.service_is_ready()
            and self.get_mission_client.service_is_ready()
        )


# ----------------------------------------------------------------------
# Behaviour-tree leaves
# ----------------------------------------------------------------------
class RosBehaviour(py_trees.behaviour.Behaviour):
    def __init__(self, name: str, ctx: MissionContext):
        super().__init__(name)
        self.ctx = ctx

    def log(self, level: str, message: str, *args):
        # rclpy's RcutilsLogger does not accept printf-style positional
        # arguments, so format the message before forwarding it.  It also keys
        # its internal context by (file, line); dispatching through separate
        # helper methods keeps one severity per call site.
        if args:
            message = message % args
        if level == "info":
            self._log_info(message)
        elif level == "warning":
            self._log_warning(message)
        elif level == "error":
            self._log_error(message)
        else:
            self._log_info(message)

    def _log_info(self, message: str):
        self.ctx.node.get_logger().info(message)

    def _log_warning(self, message: str):
        self.ctx.node.get_logger().warning(message)

    def _log_error(self, message: str):
        self.ctx.node.get_logger().error(message)


class WaitForSystem(RosBehaviour):
    """Wait for mission, ground-truth pose, services and Nav2."""

    def __init__(self, ctx: MissionContext):
        super().__init__("WaitForSystem", ctx)
        self.first_tick = None
        self.logged = False

    def initialise(self):
        self.first_tick = time.monotonic()
        self.logged = False

    def update(self):
        ctx = self.ctx
        now = time.monotonic()
        if now - getattr(self, "last_diag", 0.0) > 2.0:
            self.last_diag = now
            self.log(
                "info",
                "[DIAG] mission=%s pose=%s start_srv=%s mission_srv=%s"
                % (
                    ctx.mission is not None,
                    ctx.robot_xy is not None,
                    ctx.node.start_client.service_is_ready(),
                    ctx.node.get_mission_client.service_is_ready(),
                ),
            )
        if ctx.mission is None:
            return Status.RUNNING
        if ctx.robot_xy is None:
            return Status.RUNNING
        if not ctx.node.service_ready():
            return Status.RUNNING
        if ctx.require_nav2 and not ctx.nav2.ready():
            # Wait a bounded amount for Nav2 so the evaluator clock does not
            # start while the robot cannot move, but never hang forever if the
            # lifecycle stack fails to come up.
            if now - self.first_tick < ctx.nav2_start_timeout:
                return Status.RUNNING
        if time.monotonic() - self.first_tick < ctx.startup_delay:
            return Status.RUNNING
        if not self.logged:
            self.log("info", "Sistema pronto: missao, pose e servicos disponiveis.")
            self.logged = True
        return Status.SUCCESS


class StartChallenge(RosBehaviour):
    """Call ``/challenge04/start`` once (or wait for an external start)."""

    def __init__(self, ctx: MissionContext):
        super().__init__("StartChallenge", ctx)
        self.future = None
        self.state = "idle"
        self.last_attempt = 0.0
        self.logged_wait = False

    def initialise(self):
        self.future = None
        self.state = "idle"
        self.last_attempt = 0.0
        self.logged_wait = False

    def update(self):
        ctx = self.ctx
        if ctx.started:
            return Status.SUCCESS

        if not ctx.auto_start:
            if not self.logged_wait:
                self.log("info", "auto_start=false: aguardando /challenge04/start externo.")
                self.logged_wait = True
            return Status.RUNNING

        if self.state == "idle":
            if time.monotonic() - self.last_attempt < 1.0:
                return Status.RUNNING
            self.last_attempt = time.monotonic()
            self.future = ctx.node.start_client.call_async(Trigger.Request())
            self.state = "waiting"
            return Status.RUNNING

        if self.future is not None and self.future.done():
            try:
                response = self.future.result()
            except Exception as exc:  # pragma: no cover
                self.log("warning", "Falha ao chamar /challenge04/start: %s", exc)
                self.state = "idle"
                return Status.RUNNING
            if response.success:
                ctx.started = True
                self.log("info", "Prova iniciada: %s", response.message)
                return Status.SUCCESS
            self.log("warning", "Start recusado: %s", response.message)
            self.state = "idle"
        return Status.RUNNING


class SubmitInitialPlan(RosBehaviour):
    """Compute and submit the optimal plan for the initial mission."""

    def __init__(self, ctx: MissionContext):
        super().__init__("SubmitInitialPlan", ctx)
        self.state = "idle"
        self.sent_at = 0.0
        self.attempts = 0
        self.order = []
        self.cost = 0.0

    def initialise(self):
        self.state = "idle"
        self.attempts = 0
        self.order = []
        self.cost = 0.0

    def update(self):
        ctx = self.ctx
        if ctx.initial_plan_accepted:
            return Status.SUCCESS
        if ctx.phase == "DYNAMIC":
            # The dynamic branch owns the next submission.
            return Status.FAILURE
        if ctx.mission is None or ctx.robot_xy is None:
            return Status.RUNNING

        if self.state == "idle":
            self.order, self.cost = choose_order(
                ctx.mission, ctx.robot_xy, ctx.planning_strategy
            )
            if not self.order:
                self.log("warning", "Nenhuma tarefa pendente no plano inicial.")
                ctx.initial_plan_accepted = True
                ctx.plan = []
                return Status.SUCCESS
            ratio = route_ratio(ctx.mission, self.order, ctx.robot_xy)
            self.log(
                "info",
                "Plano inicial (%s): %s (%.2f m, ratio previsto %.3f)",
                ctx.planning_strategy,
                self.order,
                self.cost,
                ratio,
            )
            ctx.send_command({"action": "submit_plan", "task_order": self.order})
            self.sent_at = time.monotonic()
            self.state = "waiting"
            return Status.RUNNING

        if ctx.dynamic_seen:
            return Status.FAILURE

        if ctx.has_event(self.sent_at, "PLAN_ACCEPTED", phase="INITIAL"):
            ctx.initial_plan_accepted = True
            ctx.plan = list(self.order)
            self.log("info", "Plano inicial aceito pelo avaliador.")
            return Status.SUCCESS

        invalid = ctx.latest_event(self.sent_at, "PLAN_INVALID", phase="INITIAL")
        if invalid is not None:
            self.log("warning", "Plano inicial invalido: %s", invalid)
            self.attempts += 1
            if self.attempts > ctx.max_plan_retries:
                return Status.FAILURE
            self.state = "idle"
            return Status.RUNNING

        if time.monotonic() - self.sent_at > ctx.plan_timeout:
            self.attempts += 1
            if self.attempts > ctx.max_plan_retries:
                self.log("error", "Sem resposta do avaliador ao plano inicial.")
                return Status.FAILURE
            self.state = "idle"
        return Status.RUNNING


class SubmitDynamicPlan(RosBehaviour):
    """Fetch the updated mission, submit the new plan and acknowledge it."""

    REFRESH = "refresh"
    WAIT_REFRESH = "wait_refresh"
    SUBMIT = "submit"
    WAIT_ACCEPT = "wait_accept"
    SEND_ACK = "send_ack"
    WAIT_ACK = "wait_ack"

    def __init__(self, ctx: MissionContext):
        super().__init__("SubmitDynamicPlan", ctx)
        self.state = self.REFRESH
        self.future = None
        self.requested_at = 0.0
        self.sent_at = 0.0
        self.ack_at = 0.0
        self.attempts = 0
        self.order = []
        self.cost = 0.0

    def initialise(self):
        self.state = self.REFRESH
        self.future = None
        self.requested_at = 0.0
        self.attempts = 0
        self.order = []
        self.cost = 0.0

    def update(self):
        ctx = self.ctx
        if ctx.dynamic_plan_accepted and ctx.replan_acknowledged:
            return Status.SUCCESS
        if not ctx.dynamic_seen:
            return Status.FAILURE

        if self.state == self.REFRESH:
            if ctx.node.get_mission_client.service_is_ready():
                self.future = ctx.node.refresh_mission_async()
                self.requested_at = time.monotonic()
                self.state = self.WAIT_REFRESH
            else:
                # The service is normally up because the challenge already
                # started.  Do not hold the replan for the whole timeout.
                self.requested_at = time.monotonic()
                self.state = self.WAIT_REFRESH
            return Status.RUNNING

        if self.state == self.WAIT_REFRESH:
            if self.future is None:
                if time.monotonic() - self.requested_at > 0.5:
                    self.log("warning", "get_mission indisponivel; usando missao em cache.")
                    self.state = self.SUBMIT
                return Status.RUNNING
            if self.future.done():
                try:
                    response = self.future.result()
                    if response.success:
                        mission = json.loads(response.message)
                        ctx.mission = mission
                        ctx.completed |= set(mission.get("completed_tasks") or [])
                        self.log("info", "Missao dinamica atualizada via servico.")
                except Exception as exc:  # pragma: no cover
                    self.log("warning", "get_mission falhou: %s", exc)
                self.state = self.SUBMIT
                return Status.RUNNING
            if time.monotonic() - self.requested_at > ctx.plan_timeout:
                self.log("warning", "get_mission sem resposta; usando missao em cache.")
                self.state = self.SUBMIT
            return Status.RUNNING

        if self.state == self.SUBMIT:
            if ctx.mission is None or ctx.robot_xy is None:
                return Status.RUNNING
            self.order, self.cost = choose_order(
                ctx.mission, ctx.robot_xy, ctx.planning_strategy
            )
            ratio = route_ratio(ctx.mission, self.order, ctx.robot_xy) if self.order else 1.0
            self.log(
                "info",
                "Plano dinamico (%s): %s (%.2f m, ratio previsto %.3f)",
                ctx.planning_strategy,
                self.order,
                self.cost,
                ratio,
            )
            ctx.send_command({"action": "submit_plan", "task_order": self.order})
            self.sent_at = time.monotonic()
            self.state = self.WAIT_ACCEPT
            return Status.RUNNING

        if self.state == self.WAIT_ACCEPT:
            if ctx.has_event(self.sent_at, "PLAN_ACCEPTED", phase="DYNAMIC"):
                ctx.dynamic_plan_accepted = True
                ctx.plan = [tid for tid in self.order if tid not in ctx.completed]
                self.log("info", "Plano dinamico aceito pelo avaliador.")
                self.state = self.SEND_ACK
                return Status.RUNNING

            invalid = ctx.latest_event(self.sent_at, "PLAN_INVALID", phase="DYNAMIC")
            if invalid is not None:
                self.log("warning", "Plano dinamico invalido: %s", invalid)
                self.attempts += 1
                if self.attempts > ctx.max_plan_retries:
                    return Status.FAILURE
                self.state = self.SUBMIT
                return Status.RUNNING

            if time.monotonic() - self.sent_at > ctx.plan_timeout:
                self.attempts += 1
                if self.attempts > ctx.max_plan_retries:
                    self.log("error", "Sem resposta do avaliador ao plano dinamico.")
                    return Status.FAILURE
                self.state = self.SUBMIT
            return Status.RUNNING

        if self.state == self.SEND_ACK:
            ctx.send_command(
                {
                    "action": "replan_ack",
                    "reason": "plano atualizado: PACK_A bloqueada, entregas em PACK_B e T6/T7 incluidas",
                }
            )
            self.ack_at = time.monotonic()
            self.state = self.WAIT_ACK
            return Status.RUNNING

        if self.state == self.WAIT_ACK:
            if ctx.has_event(self.ack_at, "REPLAN_ACKNOWLEDGED"):
                ctx.replan_acknowledged = True
                ctx.dynamic_pending = False
                self.log("info", "Replanejamento dinamico reconhecido pelo avaliador.")
                return Status.SUCCESS

            rejected = ctx.latest_event(self.ack_at, "REPLAN_ACK_REJECTED")
            if rejected is not None:
                self.log("warning", "replan_ack rejeitado: %s", rejected)
                self.attempts += 1
                if self.attempts > ctx.max_plan_retries:
                    return Status.FAILURE
                self.state = self.SUBMIT
                return Status.RUNNING

            if time.monotonic() - self.ack_at > ctx.plan_timeout:
                self.attempts += 1
                if self.attempts > ctx.max_plan_retries:
                    self.log("error", "Sem confirmacao de replanejamento.")
                    return Status.FAILURE
                self.state = self.SUBMIT
            return Status.RUNNING

        return Status.RUNNING


class NavigateToStation(RosBehaviour):
    """Ask the evaluator to arm a station, then drive there with Nav2."""

    def __init__(self, ctx: MissionContext, task: dict):
        super().__init__("Navigate[%s->%s]" % (task["id"], task["station"]), ctx)
        self.task = task
        self.station = task["station"]
        self.start_time = 0.0
        self.blocked = False
        self.nav_sent = False
        self.nav_done_at = None
        self.retries = 0
        self.next_retry_at = 0.0
        self.dodge_until = 0.0
        self.dodge_cooldown_until = 0.0
        self.dodge_extensions = 0
        self.recovery_started_at = 0.0
        self.recovery_start_odom = None
        self.recovery_spin = False
        self.recovering_until = 0.0
        self.restart_at = 0.0
        self.spin_until = 0.0
        self.timeout_recoveries = 0

    def initialise(self):
        ctx = self.ctx
        self.start_time = time.monotonic()
        self.nav_done_at = None
        self.retries = 0
        self.next_retry_at = 0.0
        self.dodge_until = 0.0
        self.dodge_cooldown_until = 0.0
        self.dodge_extensions = 0
        self.recovery_started_at = 0.0
        self.recovery_start_odom = None
        self.recovery_spin = False
        self.recovering_until = 0.0
        self.restart_at = 0.0
        self.spin_until = 0.0
        self.timeout_recoveries = 0
        ctx.recovery_resume_pending = False
        ctx.reset_progress()
        mission = ctx.mission or {}
        self.blocked = self.station in set(mission.get("blocked_stations") or [])
        self.nav_sent = False
        if self.blocked:
            self.log(
                "error",
                "Estacao %s esta bloqueada; nenhum comando de navegacao sera enviado.",
                self.station,
            )
            return
        self._start_navigation()

    def _start_navigation(self):
        ctx = self.ctx
        station = ctx.mission["stations"][self.station]
        x, y = float(station["x"]), float(station["y"])
        # PACK_A sits only 0.35 m from cart 1's swept band; stop ~0.30 m
        # further south so the body and wheels are fully outside the band
        # while still within the evaluator's 0.65 m arrival tolerance.
        offset = ctx.station_goal_offsets.get(self.station)
        if offset is not None:
            x += float(offset[0])
            y += float(offset[1])
        ctx.send_command({"action": "navigate", "station": self.station})
        ctx.nav2.send(x, y, ctx.station_yaw(self.station))
        self.nav_sent = True
        self.nav_done_at = None
        self.log("info", "Navegando para %s (%.2f, %.2f).", self.station, x, y)

    def _retry(self) -> bool:
        if self.retries >= self.ctx.max_nav_retries:
            self.log("error", "Numero maximo de tentativas de navegacao para %s.", self.station)
            return False
        if time.monotonic() < self.next_retry_at:
            return True
        self.retries += 1
        now = time.monotonic()
        self.next_retry_at = now + 2.0
        self.restart_at = now + 2.0
        self.spin_until = now + 1.5
        self.start_time = now
        self.log(
            "warning",
            "Retentando navegacao para %s (%d) com giro de relocalizacao."
            % (self.station, self.retries),
        )
        self.ctx.nav2.cancel()
        self.ctx.request_relocalization()
        return True

    def update(self):
        ctx = self.ctx
        if self.blocked:
            return Status.FAILURE
        if ctx.dynamic_pending:
            ctx.nav2.cancel()
            return Status.FAILURE

        arrived_event = ctx.latest_event(self.start_time, "ARRIVED", station=self.station)
        if arrived_event is not None:
            # The evaluator validates a 0.65 m radius, so there is no reason to
            # keep chasing the tighter Nav2 goal once ARRIVED has been emitted.
            self.log(
                "info",
                "[MISSAO] CHEGOU em %s para a tarefa %s (distancia %.2f m); "
                "cancelando o goal do Nav2"
                % (
                    self.station,
                    self.task["id"],
                    float(arrived_event.get("distance_m", 0.0)),
                ),
            )
            ctx.nav2.cancel()
            ctx.stop_velocity()
            return Status.SUCCESS

        if ctx.recovery_resume_pending:
            # The central recovery guard validated a new pose while this leaf
            # was paused.  Previous Nav2 goal was cancelled on impact.
            ctx.recovery_resume_pending = False
            self.start_time = time.monotonic()
            self.nav_done_at = None
            ctx.reset_progress()
            self._start_navigation()
            return Status.RUNNING

        if self.dodge_until > 0.0:
            if time.monotonic() < self.dodge_until:
                command = ctx.dodge_command()
                if command is None:
                    ctx.stop_velocity()
                else:
                    ctx.send_velocity(command[0], command[1])
                return Status.RUNNING
            # Never stop with the body/wheels inside the cart's band: if the
            # nearest return is still closer than body + margin, keep moving
            # away for a short extra burst (bounded).
            if (
                ctx.scan_min_all < ctx.body_radius + 0.40
                and self.dodge_extensions < 4
            ):
                self.dodge_extensions += 1
                self.dodge_until = time.monotonic() + 0.6
                self.log(
                    "warning",
                    "Desvio estendido: obstaculo a %.2f m; mantendo distancia "
                    "antes de retomar %s."
                    % (ctx.scan_min_all, self.station),
                )
                return Status.RUNNING
            self.dodge_until = 0.0
            ctx.stop_velocity()
            ctx.no_pause_until = time.monotonic() + 1.5
            self.start_time = time.monotonic()
            self.nav_done_at = None
            ctx.reset_progress()
            self.log(
                "info",
                "Desvio concluido (frente %.2f m, esq %.2f m, dir %.2f m); "
                "retomando %s."
                % (
                    ctx.last_dodge[0],
                    ctx.last_dodge[1],
                    ctx.last_dodge[2],
                    self.station,
                ),
            )
            self._start_navigation()
            return Status.RUNNING

        if (
            time.monotonic() >= self.dodge_cooldown_until
            and ctx.obstacle_approaching()
        ):
            ctx.nav2.cancel()
            ctx.stop_velocity()
            self.dodge_until = time.monotonic() + ctx.dodge_time
            self.dodge_cooldown_until = self.dodge_until + 1.5
            self.dodge_extensions = 0
            ctx.reset_progress()
            self.log(
                "warning",
                "Obstaculo em aproximacao (%.2f m, fechamento %.2f m/s): "
                "desviando ativamente antes de seguir para %s."
                % (
                    ctx.last_approach[0],
                    ctx.last_approach[1],
                    self.station,
                ),
            )
            return Status.RUNNING

        # If the robot is pinned against an obstacle, DWB keeps producing
        # zero/oscillating trajectories (the visible trembling).  Back up a
        # little, then retry the goal.
        if self.spin_until > 0.0:
            if time.monotonic() < self.spin_until:
                ctx.send_velocity(0.0, 0.8)
                return Status.RUNNING
            ctx.stop_velocity()
            self.spin_until = 0.0

        if self.restart_at > 0.0:
            if time.monotonic() < self.restart_at:
                return Status.RUNNING
            self.restart_at = 0.0
            self.start_time = time.monotonic()
            self.nav_done_at = None
            self._start_navigation()
            return Status.RUNNING

        if self.recovering_until > 0.0:
            if time.monotonic() < self.recovering_until:
                if not self.recovery_spin:
                    blocked = ctx.rear_clearance() < 0.40
                    moved = 0.0
                    if self.recovery_start_odom is not None and ctx.odom_xy is not None:
                        moved = math.hypot(
                            ctx.odom_xy[0] - self.recovery_start_odom[0],
                            ctx.odom_xy[1] - self.recovery_start_odom[1],
                        )
                    stalled = (
                        time.monotonic() - self.recovery_started_at > 0.6
                        and moved < 0.05
                    )
                    if blocked or stalled:
                        self.recovery_spin = True
                        self.log(
                            "warning",
                            "Recuo bloqueado atras; girando no lugar para "
                            "desencaixar antes de retomar %s." % self.station,
                        )
                if self.recovery_spin:
                    ctx.send_velocity(0.0, 1.0)
                else:
                    ctx.send_velocity(ctx.backup_speed, 0.0)
                return Status.RUNNING
            ctx.stop_velocity()
            self.recovering_until = 0.0
            self.start_time = time.monotonic()
            self.nav_done_at = None
            ctx.reset_progress()
            self.log("info", "Recuperacao concluida; retomando %s." % self.station)
            self._start_navigation()
            return Status.RUNNING

        if ctx.require_nav2 and ctx.nav2.ready() and ctx.is_stuck():
            self.log(
                "warning",
                "Sem progresso rumo a %s; recuando antes de tentar novamente."
                % self.station,
            )
            ctx.nav2.cancel()
            ctx.request_relocalization()
            self.recovering_until = time.monotonic() + ctx.backup_time
            self.recovery_started_at = time.monotonic()
            self.recovery_start_odom = ctx.odom_xy
            self.recovery_spin = False
            ctx.send_velocity(ctx.backup_speed, 0.0)
            ctx.reset_progress()
            return Status.RUNNING

        rejected = ctx.latest_event(self.start_time, "NAVIGATION_REJECTED", station=self.station)
        if rejected is not None:
            if rejected.get("reason") == "station_blocked":
                self.log("warning", "Avaliador bloqueou %s; replanejando.", self.station)
                ctx.dynamic_seen = True
                ctx.dynamic_pending = True
            return Status.FAILURE

        nav_state = ctx.nav2.state
        if nav_state == Nav2Bridge.REJECTED or nav_state == Nav2Bridge.ERROR:
            if not self._retry():
                return Status.FAILURE
            return Status.RUNNING

        if nav_state == Nav2Bridge.DONE:
            if ctx.nav2.succeeded:
                if self.nav_done_at is None:
                    self.nav_done_at = time.monotonic()
                if time.monotonic() - self.nav_done_at > ctx.arrival_grace:
                    # Nav2 reached its goal but the evaluator has not emitted
                    # ARRIVED yet (for example due to a small map offset).
                    if not self._retry():
                        return Status.FAILURE
            else:
                if not self._retry():
                    return Status.FAILURE
            return Status.RUNNING

        if time.monotonic() - self.start_time > ctx.navigate_timeout:
            if self.timeout_recoveries < 2:
                self.timeout_recoveries += 1
                self.log(
                    "warning",
                    "Timeout de navegacao para %s; recuando e tentando de novo."
                    % self.station,
                )
                ctx.nav2.cancel()
                ctx.request_relocalization()
                self.recovering_until = time.monotonic() + ctx.backup_time
                ctx.send_velocity(ctx.backup_speed, 0.0)
                ctx.reset_progress()
                return Status.RUNNING
            self.log("error", "Timeout de navegacao para %s.", self.station)
            ctx.nav2.cancel()
            ctx.stop_velocity()
            return Status.FAILURE

        return Status.RUNNING

    def terminate(self, new_status):
        if new_status != Status.SUCCESS:
            self.ctx.nav2.cancel()
            self.ctx.stop_velocity()


class CompleteTask(RosBehaviour):
    """Send the logical completion command and wait for confirmation."""

    def __init__(self, ctx: MissionContext, task: dict):
        super().__init__("Complete[%s]" % task["id"], ctx)
        self.task = task
        self.start_time = 0.0
        self.sent = False

    def initialise(self):
        self.start_time = time.monotonic()
        self.sent = False
        # Always ask the evaluator.  If the task was completed by an earlier
        # attempt it replies ``already_completed``, which is treated as success.
        self.ctx.send_command({"action": "complete", "task_id": self.task["id"]})
        self.sent = True

    def update(self):
        ctx = self.ctx
        task_id = self.task["id"]
        if task_id in ctx.completed:
            self.log(
                "info",
                "[MISSAO] TAREFA CONCLUIDA: %s em %s"
                % (task_id, self.task["station"]),
            )
            return Status.SUCCESS
        if not self.sent:
            # Already completed before this leaf was initialised.
            return Status.SUCCESS

        if ctx.has_event(self.start_time, "TASK_COMPLETED", task_id=task_id):
            self.log(
                "info",
                "[MISSAO] TAREFA CONCLUIDA: %s em %s"
                % (task_id, self.task["station"]),
            )
            return Status.SUCCESS

        rejected = ctx.latest_event(self.start_time, "TASK_REJECTED", task_id=task_id)
        if rejected is not None:
            reason = rejected.get("reason")
            if reason == "already_completed":
                self.log(
                    "info",
                    "[MISSAO] TAREFA JA ESTAVA CONCLUIDA: %s em %s"
                    % (task_id, self.task["station"]),
                )
                return Status.SUCCESS
            self.log("warning", "Tarefa %s rejeitada: %s", task_id, rejected)
            return Status.FAILURE

        if time.monotonic() - self.start_time > ctx.complete_timeout:
            self.log("error", "Timeout ao concluir a tarefa %s.", task_id)
            return Status.FAILURE
        return Status.RUNNING


class ExecuteTasks(RosBehaviour):
    """Tick a per-task ``Navigate -> Complete`` sequence for the current plan."""

    def __init__(self, ctx: MissionContext):
        super().__init__("ExecuteTasks", ctx)
        self.child = None
        self.index = 0
        self.task_ids: List[str] = []
        self.task_retries: Dict[str, int] = {}

    def initialise(self):
        self.child = None
        self.index = 0
        self.task_retries = {}
        ctx = self.ctx
        self.task_ids = list(ctx.plan)
        self.log(
            "info",
            "Executando plano: %s (concluidas: %s)",
            self.task_ids,
            sorted(ctx.completed),
        )

    def _build_child(self, task: dict):
        sequence = py_trees.composites.Sequence(
            name="Task[%s]" % task["id"], memory=True
        )
        sequence.add_children(
            [
                NavigateToStation(self.ctx, task),
                CompleteTask(self.ctx, task),
            ]
        )
        sequence.setup()
        return sequence

    def update(self):
        ctx = self.ctx
        if ctx.dynamic_pending:
            ctx.nav2.cancel()
            if self.child is not None:
                self.child.terminate(Status.INVALID)
                self.child = None
            return Status.FAILURE

        if self.index >= len(self.task_ids):
            self.log("info", "Todas as tarefas do plano atual foram concluidas.")
            return Status.SUCCESS

        task_id = self.task_ids[self.index]
        task = task_table((ctx.mission or {}).get("tasks", [])).get(task_id)
        if task is None:
            self.log("error", "Tarefa %s nao existe mais na missao.", task_id)
            return Status.FAILURE

        if self.child is None:
            self.child = self._build_child(task)
            self.log(
                "info",
                "[MISSAO] INICIANDO TAREFA %s -> %s"
                % (task_id, task["station"]),
            )

        # py_trees 2.x Behaviour.tick() is a generator; tick_once() consumes it
        # and the resulting status is stored on the child.
        self.child.tick_once()
        status = self.child.status
        if status == Status.SUCCESS:
            self.child = None
            self.index += 1
            return Status.RUNNING
        if status == Status.FAILURE:
            retries = self.task_retries.get(task_id, 0)
            if retries < 1 and not ctx.dynamic_pending:
                self.task_retries[task_id] = retries + 1
                self.log("warning", "Retentando tarefa %s uma vez.", task_id)
                self.child.terminate(Status.INVALID)
                self.child = None
                return Status.RUNNING
            self.log("error", "Tarefa %s falhou definitivamente.", task_id)
            return Status.FAILURE
        return Status.RUNNING

    def terminate(self, new_status):
        if self.child is not None:
            self.child.terminate(new_status)
            self.child = None
        if new_status != Status.SUCCESS:
            self.ctx.nav2.cancel()


class WaitForDynamic(RosBehaviour):
    """Keep the mission alive when the initial tasks finish before 45 s.

    The evaluator only finishes after the dynamic event and T6/T7.  Without
    this leaf the planner would shut down after T1..T5 and never handle the
    dynamic update, losing both the new tasks and the replanning score.
    """

    def __init__(self, ctx: MissionContext):
        super().__init__("WaitForDynamic", ctx)
        self.logged = False

    def initialise(self):
        self.logged = False

    def update(self):
        ctx = self.ctx
        if ctx.finished:
            return Status.SUCCESS
        if ctx.dynamic_seen:
            # Fail the initial branch so the selector runs DynamicReplan.
            return Status.FAILURE
        if not self.logged:
            self.log(
                "info",
                "Tarefas iniciais concluidas; aguardando o evento dinamico.",
            )
            self.logged = True
        return Status.RUNNING


class LogFinalScore(RosBehaviour):
    """Log the evaluator score after the task tree finishes."""

    def __init__(self, ctx: MissionContext):
        super().__init__("LogFinalScore", ctx)
        self.requested = False
        self.future = None
        self.requested_at = 0.0

    def initialise(self):
        self.requested = False
        self.future = None
        self.requested_at = 0.0

    def update(self):
        ctx = self.ctx
        if not self.requested:
            self.requested = True
            if ctx.node.get_score_client.service_is_ready():
                self.future = ctx.node.get_score_client.call_async(Trigger.Request())
                self.requested_at = time.monotonic()
            return Status.RUNNING
        if self.future is not None and self.future.done():
            try:
                response = self.future.result()
                if response.success:
                    self.log("info", "PONTUACAO FINAL: %s", response.message)
            except Exception as exc:  # pragma: no cover
                self.log("warning", "Falha ao consultar pontuacao: %s", exc)
            return Status.SUCCESS
        if time.monotonic() - self.requested_at > 3.0:
            if ctx.score is not None:
                self.log("info", "PONTUACAO: %s", json.dumps(ctx.score, ensure_ascii=False))
            return Status.SUCCESS
        return Status.RUNNING


class PoseRecoveryGuard(RosBehaviour):
    """Pause the whole mission while the central pose recovery converges.

    Putting this around the mission flow (instead of only inside the navigation
    leaf) means a pose recovery triggered during ``CompleteTask`` or
    ``WaitForDynamic`` is also handled instead of being deferred indefinitely.
    """

    def __init__(self, ctx: MissionContext, child):
        super().__init__("PoseRecoveryGuard", ctx)
        self.child = child

    def setup(self, **kwargs):
        self.child.setup(**kwargs)

    def update(self):
        if self.ctx.handle_pose_recovery():
            return Status.RUNNING
        self.child.tick_once()
        return self.child.status

    def terminate(self, new_status):
        self.child.terminate(new_status)


def build_tree(ctx: MissionContext) -> py_trees.behaviour.Behaviour:
    """Build the task-level behaviour tree."""
    initial_branch = py_trees.composites.Sequence("InitialMission", memory=True)
    initial_branch.add_children(
        [
            SubmitInitialPlan(ctx),
            ExecuteTasks(ctx),
            WaitForDynamic(ctx),
        ]
    )

    dynamic_branch = py_trees.composites.Sequence("DynamicReplan", memory=True)
    dynamic_branch.add_children(
        [
            SubmitDynamicPlan(ctx),
            ExecuteTasks(ctx),
        ]
    )

    mission_flow = py_trees.composites.Selector("PlanOrReplan", memory=False)
    mission_flow.add_children([initial_branch, dynamic_branch])
    guarded_flow = PoseRecoveryGuard(ctx, mission_flow)

    root = py_trees.composites.Sequence("WarehouseMission", memory=True)
    root.add_children(
        [
            WaitForSystem(ctx),
            StartChallenge(ctx),
            guarded_flow,
            LogFinalScore(ctx),
        ]
    )

    # Transient failures (a rejected goal, a missed event) should restart the
    # tree instead of terminating the node.
    return py_trees.decorators.Retry(
        name="RetryMission",
        child=root,
        num_failures=1000,
    )


def main(args=None):
    rclpy.init(args=args)
    node = TaskPlannerNode()
    tree = py_trees.trees.BehaviourTree(build_tree(node.ctx))
    tree.setup(timeout=15.0)

    tick_rate = float(node.get_parameter("tick_rate").value)
    period = 1.0 / max(tick_rate, 1.0)
    next_tick = time.monotonic()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            if now >= next_tick:
                tree.tick()
                next_tick = now + period
            if tree.root.status == Status.SUCCESS:
                node.get_logger().info("Arvore de comportamentos concluiu a missao.")
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.ctx.nav2.cancel()
        tree.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
