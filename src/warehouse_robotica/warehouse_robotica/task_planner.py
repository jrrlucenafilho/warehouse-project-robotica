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
import time
from collections import deque
from typing import Dict, List, Optional

import numpy as np
import py_trees
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from tf2_msgs.msg import TFMessage

try:  # fast Euclidean distance transform; optional at runtime
    from scipy.ndimage import distance_transform_edt
except ImportError:  # pragma: no cover - fallback below
    distance_transform_edt = None

from warehouse_robotica.obstacle_avoidance import (
    FreeSpaceMap,
    ObstacleTracker,
    closest_approach,
    free_segment_ends,
    obstacle_radius,
    plan_escape,
    scan_points,
    sector_clearance,
    segment_clusters,
    transform_points,
    wrap_angle,
)
from warehouse_robotica.localization_watchdog import AmclFreezeDetector, compose
from warehouse_robotica.planner import (
    choose_order,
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
        self.odom_speed = 0.0
        self.odom_vel = (0.0, 0.0)
        self.odom_yaw_rate = 0.0
        self.odom_speed_ref = None
        self.last_course_correct = 0.0
        self.last_relocalize = 0.0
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
        self.scan_match_checked_at = 0.0
        self.scan_match_last_log = 0.0
        self.scan_mismatch_count = 0
        self._scan_metrics_cache = None
        self._scan_metrics_cache_key = None
        self._scan_metrics_cache_time = 0.0
        self.last_scan = None
        # AMCL watchdog: the detector is fed from /tf and /scan; while
        # amcl_recovering is True the mission is paused (AmclWatchdogGuard).
        self.amcl_watchdog = AmclFreezeDetector(
            float(node.get_parameter("amcl_transform_tolerance_sec").value)
        )
        self.amcl_recovering = False
        self.amcl_pose_stamp = None
        # Nav2 watchdog: True while the navigation stack is being restarted.
        self.nav_restarting = False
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
        self.recovery_hold_checked_at = 0.0
        self.recovery_resume_pending = False
        self.replan_requested = False
        self.last_replan_request = 0.0
        self.pose_stable_since = time.monotonic()
        self.last_stability_pose = None
        self.rescan_active = False
        self.rescan_until = 0.0
        self.rescan_started = 0.0
        self.rescan_accumulated = 0.0
        self.rescan_last_odom_yaw = 0.0
        self.rescan_speed = float(node.get_parameter("rescan_speed").value)
        self.rescan_duration = float(node.get_parameter("rescan_duration_sec").value)
        if self.rescan_duration <= 0.0:
            self.rescan_duration = (2.0 * math.pi) / max(self.rescan_speed, 0.1)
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
        self.evasion_enabled = bool(
            node.get_parameter("obstacle_avoidance_enabled").value
        )
        self.obstacle_detect_range = float(
            node.get_parameter("obstacle_detect_range_m").value
        )
        self.obstacle_cluster_gap = float(
            node.get_parameter("obstacle_cluster_gap_m").value
        )
        self.obstacle_min_radius = float(
            node.get_parameter("obstacle_min_radius_m").value
        )
        self.robot_radius = float(node.get_parameter("robot_radius_m").value)
        self.obstacle_margin = float(
            node.get_parameter("obstacle_safety_margin_m").value
        )
        self.threat_horizon = float(
            node.get_parameter("obstacle_threat_horizon_sec").value
        )
        self.moving_threat_horizon = float(
            node.get_parameter("obstacle_moving_threat_horizon_sec").value
        )
        self.nav_goal_xy = None
        self.evasion_linear_speed = float(
            node.get_parameter("evasion_linear_speed").value
        )
        self.evasion_angular_speed = float(
            node.get_parameter("evasion_angular_speed").value
        )
        self.evasion_max_wait = float(node.get_parameter("evasion_max_wait_sec").value)
        self.free_space = FreeSpaceMap()
        self.obstacle_tracker = ObstacleTracker(
            min_speed=float(node.get_parameter("obstacle_min_speed").value),
            max_speed=float(node.get_parameter("obstacle_max_speed").value),
        )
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

    # ------------------------------------------------------------------
    # Moving obstacles (LiDAR only)
    # ------------------------------------------------------------------
    def update_obstacle_tracker(self, msg) -> None:
        """Feed the tracker with the scan points that entered free space.

        Everything happens in the odometry frame, which is continuous: the
        free-space test and the velocity estimate do not depend on the AMCL
        pose, so a localisation error cannot turn a shelf into a "moving"
        object.
        """
        if not self.evasion_enabled or self.odom_xy is None:
            return
        # Scan and odometry are not time-synchronised; while turning the
        # points smear by several centimetres per scan and would fake motion.
        if abs(self.odom_yaw_rate) > 0.6:
            return
        range_min = max(float(msg.range_min), 0.15)
        ox, oy, oyaw = self.odom_xy[0], self.odom_xy[1], self.odom_yaw
        hits = transform_points(
            scan_points(
                msg.ranges,
                msg.angle_min,
                msg.angle_increment,
                range_min,
                self.obstacle_detect_range,
            ),
            ox,
            oy,
            oyaw,
        )
        free_ends = transform_points(
            free_segment_ends(
                msg.ranges,
                msg.angle_min,
                msg.angle_increment,
                range_min,
                self.obstacle_detect_range,
            ),
            ox,
            oy,
            oyaw,
        )
        now = time.monotonic()
        dynamic = self.free_space.update(now, (ox, oy), hits, free_ends)
        clusters = [
            c
            for c in segment_clusters(hits[dynamic], self.obstacle_cluster_gap, 3)
            if c.extent <= 1.6  # longer segments are walls, not carts
        ]
        self.obstacle_tracker.update(now, clusters)

    def dynamic_threat(self):
        """Most urgent moving object predicted to pass too close, or None.

        Standing still, the object is extrapolated over a long horizon (will
        it run into where I am?).  While driving, the prediction uses the
        relative motion over a short horizon (am I about to meet it?), so the
        robot does not stop for a cart whose lane it would simply cross.
        Objects that are already moving away are ignored.
        """
        if not self.evasion_enabled or self.odom_xy is None:
            return None
        now = time.monotonic()
        robot_moving = math.hypot(*self.odom_vel) > 0.10
        # Close to the goal the robot is about to stop there: judge the
        # situation as if it were already standing still.
        near_goal = (
            self.nav_goal_xy is not None
            and self.robot_xy is not None
            and math.hypot(
                self.nav_goal_xy[0] - self.robot_xy[0],
                self.nav_goal_xy[1] - self.robot_xy[1],
            )
            < 1.5
        )
        best = None
        for track in self.obstacle_tracker.moving(now):
            rel_x = track.x - self.odom_xy[0]
            rel_y = track.y - self.odom_xy[1]
            safe = (
                obstacle_radius(track.extent, self.obstacle_min_radius)
                + self.robot_radius
                + self.obstacle_margin
            )
            predictions = []
            if robot_moving:
                predictions.append(
                    closest_approach(
                        rel_x,
                        rel_y,
                        track.vx - self.odom_vel[0],
                        track.vy - self.odom_vel[1],
                        self.moving_threat_horizon,
                    )
                )
            if not robot_moving or near_goal:
                predictions.append(
                    closest_approach(rel_x, rel_y, track.vx, track.vy, self.threat_horizon)
                )
            for t_hit, d_hit in predictions:
                if t_hit > 0.0 and d_hit < safe:
                    if best is None or t_hit < best[1]:
                        best = (track, t_hit, d_hit, safe)
        return best

    def goal_in_odom(self):
        """Current navigation goal expressed in the odometry frame."""
        if self.nav_goal_xy is None or self.robot_xy is None or self.odom_xy is None:
            return None
        dx = self.nav_goal_xy[0] - self.robot_xy[0]
        dy = self.nav_goal_xy[1] - self.robot_xy[1]
        c, s = math.cos(self.robot_yaw), math.sin(self.robot_yaw)
        fx, fy = c * dx + s * dy, -s * dx + c * dy  # goal in the robot frame
        c, s = math.cos(self.odom_yaw), math.sin(self.odom_yaw)
        return (
            self.odom_xy[0] + c * fx - s * fy,
            self.odom_xy[1] + s * fx + c * fy,
        )

    def clearance(self, rel_angle: float) -> float:
        """Free LiDAR range in a direction relative to the robot heading."""
        msg = self.last_scan
        if msg is None or not msg.ranges:
            return 0.0
        return sector_clearance(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, rel_angle
        )

    def plan_evasion(self, track, safe_distance: float):
        return plan_escape(
            self.odom_xy[0],
            self.odom_xy[1],
            self.odom_yaw,
            track.x,
            track.y,
            track.vx,
            track.vy,
            safe_distance,
            self.clearance,
            robot_radius=self.robot_radius,
            linear_speed=self.evasion_linear_speed,
            angular_speed=self.evasion_angular_speed,
            goal=self.goal_in_odom(),
        )

    def request_relocalization(self) -> bool:
        now = time.monotonic()
        if now - self.last_relocalize < self.relocalize_cooldown:
            return False
        self.last_relocalize = now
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

    def note_pose_stability(self, now: float) -> None:
        """Track how long the AMCL mean has stayed put (recovery only)."""
        if self.robot_xy is None:
            self.last_stability_pose = None
            self.pose_stable_since = now
            return
        current = (self.robot_xy[0], self.robot_xy[1], self.robot_yaw)
        if self.last_stability_pose is None:
            self.last_stability_pose = current
            self.pose_stable_since = now
            return
        previous = self.last_stability_pose
        moved = math.hypot(current[0] - previous[0], current[1] - previous[1])
        turned = abs(_angle_difference(current[2], previous[2]))
        if moved > 0.20 or turned > 0.10:
            self.last_stability_pose = current
            self.pose_stable_since = now

    @property
    def pose_stable_for(self) -> float:
        return time.monotonic() - self.pose_stable_since

    def pose_prediction_error(self) -> float:
        """Distance between AMCL and the odometry-dead-reckoned anchor."""
        predicted = self.predicted_pose()
        if predicted is None or self.robot_xy is None:
            return 0.0
        return math.hypot(
            self.robot_xy[0] - predicted[0],
            self.robot_xy[1] - predicted[1],
        )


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

        # A scan that does not fit the map at this pose is decisive.
        metrics = None
        if self.scan_match_enabled:
            metrics = self.scan_map_metrics(self.last_scan)
            if not self.scan_pose_ok(metrics):
                return False

        covariance_ok = math.sqrt(self.amcl_cov_xy) <= 0.90
        if self.amcl_cov_yaw is not None:
            covariance_ok = covariance_ok and math.sqrt(self.amcl_cov_yaw) <= 0.80
        prediction_ok = True
        predicted = self.predicted_pose()
        if predicted is not None and self.recovery_position_tolerance > 0.0:
            error = math.hypot(x - predicted[0], y - predicted[1])
            prediction_ok = error <= self.recovery_position_tolerance

        if covariance_ok and prediction_ok:
            return True
        if not self.scan_match_enabled or metrics is None:
            return False

        # A collision can shove the robot further than the odometry anchor and
        # leave the particle cloud broad along a corridor.  Accept a stable
        # mean only when the scan is *strongly* consistent and the Gauss-Newton
        # matcher agrees with it; a weak match in a symmetric shelf row must
        # not re-anchor AMCL to a wrong pose.
        ratio, inliers, inside, total, through, through_ratio = metrics
        if ratio < 0.55 or through_ratio > 0.25:
            return False
        if self.pose_stable_for < 1.0:
            return False
        refined = self.refine_pose(
            self.last_scan, (x, y, self.robot_yaw)
        )
        if refined is None:
            return False
        pose, score = refined
        moved = math.hypot(pose[0] - x, pose[1] - y)
        turned = abs(_angle_difference(pose[2], self.robot_yaw))
        if score >= 0.65 and moved <= 0.40 and turned <= 0.20:
            self.node.get_logger().warning(
                "[MISSAO] Recuperacao aceita pelo scan: %.0f%% inliers, "
                "%.0f%% atraves de parede, cov %.2f m, alinhamento %.0f%%."
                % (
                    100.0 * ratio,
                    100.0 * through_ratio,
                    math.sqrt(self.amcl_cov_xy),
                    100.0 * score,
                )
            )
            return True
        return False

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
        self.node.clear_plan_display()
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
            # A later scan-match correction (or a cart moving away) can make
            # the pose valid again.  Re-check instead of holding forever.
            if now - self.recovery_hold_checked_at >= 1.0:
                self.recovery_hold_checked_at = now
                if self.amcl_valid():
                    self.recovery_hold = False
                    self.relocalize_pending = False
                    self.rescan_active = False
                    self.recovery_attempts = 0
                    self.recovery_cycles = 0
                    self.recovery_resume_pending = True
                    self.recovery_locked_until = now + self.recovery_lock
                    self.node._publish_initial_pose(
                        self.robot_xy[0], self.robot_xy[1], self.robot_yaw,
                        cov_xy=0.25, cov_yaw=0.10,
                    )
                    self.suppress_amcl_jump_until = now + 2.0
                    self.update_pose_baseline()
                    self.node.get_logger().info(
                        "[MISSAO] Pose voltou a conferir com o mapa; "
                        "retomando a missao."
                    )
                    return False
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
            self.node._publish_initial_pose(
                self.robot_xy[0], self.robot_xy[1], self.robot_yaw,
                cov_xy=0.25, cov_yaw=0.10,
            )
            self.suppress_amcl_jump_until = now + 2.0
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
        self.recovery_hold = False
        self.recovery_hold_checked_at = 0.0
        self.relocalize_pending = False
        self.rescan_active = False
        self.recovery_attempts = 0
        self.recovery_cycles = 0
        self.recovery_resume_pending = False
        self.replan_requested = False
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
        # Moving-obstacle avoidance (LiDAR tracking + escape manoeuvre).
        self.declare_parameter("obstacle_avoidance_enabled", True)
        self.declare_parameter("obstacle_detect_range_m", 5.0)
        self.declare_parameter("obstacle_cluster_gap_m", 0.30)
        self.declare_parameter("obstacle_min_speed", 0.15)
        self.declare_parameter("obstacle_max_speed", 1.5)
        self.declare_parameter("obstacle_min_radius_m", 0.35)
        self.declare_parameter("robot_radius_m", 0.30)
        self.declare_parameter("obstacle_safety_margin_m", 0.15)
        self.declare_parameter("obstacle_threat_horizon_sec", 5.0)
        self.declare_parameter("obstacle_moving_threat_horizon_sec", 3.0)
        self.declare_parameter("evasion_linear_speed", 0.35)
        self.declare_parameter("evasion_angular_speed", 1.2)
        self.declare_parameter("evasion_max_wait_sec", 12.0)
        # AMCL watchdog (restart AMCL when it silently stops publishing map->odom).
        self.declare_parameter("amcl_watchdog_enabled", True)
        # Age of the newest map->odom stamp relative to the laser: stop the
        # robot above pause_sec, restart AMCL above restart_sec.  Must match
        # AMCL's transform_tolerance (nav2_params.yaml).
        self.declare_parameter("amcl_watchdog_pause_sec", 0.8)
        self.declare_parameter("amcl_watchdog_restart_sec", 1.5)
        self.declare_parameter("amcl_transform_tolerance_sec", 1.0)
        self.declare_parameter("amcl_watchdog_cooldown_sec", 10.0)
        self.declare_parameter(
            "amcl_lifecycle_manager", "lifecycle_manager_localization"
        )
        # Nav2 watchdog: the controller keeps receiving global plans but can
        # no longer follow them (a Nav2 node lost map->odom).
        self.declare_parameter("nav_watchdog_enabled", True)
        self.declare_parameter("nav_watchdog_timeout_sec", 3.0)
        self.declare_parameter("nav_watchdog_cooldown_sec", 20.0)
        self.declare_parameter("nav_lifecycle_manager", "lifecycle_manager_navigation")
        self.declare_parameter("relocalize_cooldown_sec", 8.0)
        self.declare_parameter("stuck_timeout_sec", 8.0)
        self.declare_parameter("backup_time_sec", 2.0)
        self.declare_parameter("backup_speed", -0.18)
        self.declare_parameter("odom_divergence_threshold_m", 1.2)
        self.declare_parameter("recovery_position_tolerance_m", 2.0)
        self.declare_parameter("recovery_lock_sec", 10.0)
        self.declare_parameter("pose_search_min_score", 0.55)
        self.declare_parameter("course_correct_min_m", 0.30)
        self.declare_parameter("course_correct_min_yaw_rad", 0.15)
        self.declare_parameter("max_recovery_attempts", 3)
        self.declare_parameter("max_recovery_cycles", 3)
        self.declare_parameter("rescan_speed", 1.2)
        self.declare_parameter("rescan_duration_sec", 0.0)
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
        self.ctx = MissionContext(self)

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.command_pub = self.create_publisher(String, "/challenge04/commands", 50)
        self.plan_pub = self.create_publisher(Path, "/plan", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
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

        # AMCL watchdog.  AMCL republishes map->odom for every laser scan it
        # processes (even when the robot stands still), so a silent /tf while
        # scans keep arriving means AMCL froze.
        self.amcl_watchdog_enabled = bool(
            self.get_parameter("amcl_watchdog_enabled").value
        )
        self.amcl_watchdog_cooldown = float(
            self.get_parameter("amcl_watchdog_cooldown_sec").value
        )
        self.amcl_watchdog_pause = float(
            self.get_parameter("amcl_watchdog_pause_sec").value
        )
        self.amcl_watchdog_restart = float(
            self.get_parameter("amcl_watchdog_restart_sec").value
        )
        manager = str(self.get_parameter("amcl_lifecycle_manager").value).strip("/")
        self.manage_localization_client = self.create_client(
            ManageLifecycleNodes, "/%s/manage_nodes" % manager
        )
        self.amcl_state_client = self.create_client(GetState, "/amcl/get_state")
        self.create_subscription(TFMessage, "/tf", self._tf_cb, 100)
        self._wd_state = "IDLE"
        self._wd_commands = []
        self._wd_attempt = 0
        self._wd_future = None
        self._wd_state_future = None
        self._wd_state_asked_at = 0.0
        self._wd_started = 0.0
        self._wd_phase_started = 0.0
        self._wd_cooldown_until = 0.0
        self._wd_map_to_odom = None
        self._wd_reseed = None
        self._wd_tf_count_at_reseed = 0
        self._wd_stale_ticks = 0
        self._wd_fresh_ticks = 0
        self._wd_sim_now = 0.0
        self.create_timer(0.25, self._amcl_watchdog_step)

        # Nav2 watchdog.  The controller republishes the plan it receives
        # (received_global_plan, ~1 Hz) and the part it managed to bring into
        # the local frame (transformed_global_plan, every control cycle).
        # Plans arriving without transformed ones means the controller cannot
        # follow them: "Transform data too old" (controller lost map->odom) or
        # "Resulting plan has 0 poses" (planner_server lost it and plans from
        # an old pose).  A restart recreates the TF listeners of Nav2.
        self.nav_watchdog_enabled = bool(self.get_parameter("nav_watchdog_enabled").value)
        self.nav_watchdog_timeout = float(self.get_parameter("nav_watchdog_timeout_sec").value)
        self.nav_watchdog_cooldown = float(self.get_parameter("nav_watchdog_cooldown_sec").value)
        nav_manager = str(self.get_parameter("nav_lifecycle_manager").value).strip("/")
        self.manage_navigation_client = self.create_client(
            ManageLifecycleNodes, "/%s/manage_nodes" % nav_manager
        )
        self.create_subscription(Path, "/received_global_plan", self._received_plan_cb, 1)
        self.create_subscription(
            Path, "/transformed_global_plan", self._transformed_plan_cb, 1
        )
        self._nav_bad_since = None
        self._nav_last_transformed = 0.0
        self._nav_plan_start = None
        self._nav_state = "IDLE"
        self._nav_commands = []
        self._nav_future = None
        self._nav_started = 0.0
        self._nav_phase_started = 0.0
        self._nav_cooldown_until = 0.0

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
                self.ctx.odom_vel = (
                    0.7 * self.ctx.odom_vel[0]
                    + 0.3 * (self.ctx.odom_xy[0] - previous[0]) / dt,
                    0.7 * self.ctx.odom_vel[1]
                    + 0.3 * (self.ctx.odom_xy[1] - previous[1]) / dt,
                )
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
        self.ctx.amcl_pose_stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        now = time.monotonic()
        previous = self.ctx.last_amcl_xy
        previous_time = self.ctx.last_amcl_time
        self.ctx.robot_xy = (float(pose.position.x), float(pose.position.y))
        self.ctx.robot_yaw = _quaternion_to_yaw(pose.orientation)
        self.ctx.amcl_cov_xy = max(
            float(msg.pose.covariance[0]), float(msg.pose.covariance[7])
        )
        self.ctx.amcl_cov_yaw = float(msg.pose.covariance[35])
        self.ctx.note_pose_stability(now)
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
                if (
                    self.ctx.nav2.state in (Nav2Bridge.ACCEPTING, Nav2Bridge.ACTIVE)
                    and now - self.ctx.last_replan_request >= 3.0
                ):
                    self.ctx.replan_requested = True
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
        self.ctx.last_scan = msg
        self.ctx.amcl_watchdog.on_scan(
            msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        )
        self.ctx.update_obstacle_tracker(msg)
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
                    if (
                        ctx.nav2.state in (Nav2Bridge.ACCEPTING, Nav2Bridge.ACTIVE)
                        and now - ctx.last_replan_request >= 3.0
                    ):
                        ctx.replan_requested = True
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

    def clear_plan_display(self) -> None:
        """Clear the last global path so RViz does not show a detached plan."""
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        self.plan_pub.publish(msg)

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

    # ------------------------------------------------------------------
    # AMCL watchdog
    # ------------------------------------------------------------------
    def _tf_cb(self, msg: TFMessage):
        # Called for every /tf message (~100/s): keep it to a string compare.
        for tf in msg.transforms:
            if tf.child_frame_id in ("odom", "/odom") and tf.header.frame_id in (
                "map",
                "/map",
            ):
                t = tf.transform
                self.ctx.amcl_watchdog.on_map_to_odom(
                    tf.header.stamp.sec + 1e-9 * tf.header.stamp.nanosec,
                    (
                        float(t.translation.x),
                        float(t.translation.y),
                        _quaternion_to_yaw(t.rotation),
                    ),
                )

    def _amcl_watchdog_step(self):
        """Keep Nav2 from driving on a stale map->odom correction (4 Hz).

        IDLE -> STALE (robot held still) -> back to IDLE when the correction
        is fresh again, or -> COMMAND (PAUSE, RESUME) -> VERIFY -> IDLE when
        it stays stale; a second attempt runs RESET + STARTUP.  After the
        restart AMCL is re-seeded with "last AMCL correction + odometry".
        """
        self._nav_watchdog_step(time.monotonic())
        if not self.amcl_watchdog_enabled:
            return
        ctx = self.ctx
        wd = ctx.amcl_watchdog
        now = time.monotonic()
        # Simulation clock: stops with Gazebo, so a paused world never looks
        # stale, but keeps going when the laser or AMCL stalls.
        sim_now = self.get_clock().now().nanoseconds * 1e-9
        self._wd_sim_now = sim_now
        self._wd_report_amcl_state(now)

        if self._wd_state == "IDLE":
            if now < self._wd_cooldown_until or not wd.stale(self.amcl_watchdog_pause, sim_now):
                self._wd_stale_ticks = 0
                return
            # Two checks in a row (0.25 s apart) filter a single late scan.
            self._wd_stale_ticks += 1
            if self._wd_stale_ticks >= 2:
                self._wd_pause(now)
            return

        # Keep the pose checks quiet while AMCL restarts and re-converges.
        ctx.suppress_amcl_jump_until = max(ctx.suppress_amcl_jump_until, now + 4.0)
        ctx.recovery_locked_until = max(ctx.recovery_locked_until, now + 4.0)

        if self._wd_state == "STALE":
            if not wd.stale(self.amcl_watchdog_pause, sim_now):
                self.get_logger().info(
                    "[AMCL] Vigia: correcao map->odom voltou sozinha apos %.1f s; "
                    "retomando a missao." % (now - self._wd_started)
                )
                self._wd_finish(now, cooldown=0.0)
            elif wd.age(sim_now) > self.amcl_watchdog_restart:
                self._wd_begin_restart(now)
            return

        if self._wd_state == "COMMAND":
            future = self._wd_future
            if future is not None and not future.done():
                if now - self._wd_phase_started > 20.0:
                    self._wd_next_attempt(now, "o gerenciador de ciclo de vida nao respondeu")
                return
            reply = future.result() if future is not None else None
            command = self._wd_commands.pop(0)
            if reply is None or not reply.success:
                self._wd_next_attempt(now, "comando %s falhou" % command)
                return
            self.get_logger().info("[AMCL] Vigia: %s da localizacao concluido." % command)
            if self._wd_commands:
                self._wd_send_command(now)
                return
            self._wd_reseed_pose(now)
            return

        if self._wd_state == "VERIFY":
            # Fresh for a few checks, and enough transforms that the reported
            # map->odom reflects the re-seeded pose (not AMCL's HOME reset).
            fresh = wd.armed and not wd.stale(self.amcl_watchdog_pause, sim_now)
            self._wd_fresh_ticks = self._wd_fresh_ticks + 1 if fresh else 0
            if self._wd_fresh_ticks >= 2 and wd.tf_count >= self._wd_tf_count_at_reseed + 5:
                self._wd_success(now)
            elif now - self._wd_phase_started > 6.0:
                self._wd_next_attempt(now, "map->odom continua velha apos o reinicio")

    def _wd_pause(self, now):
        """Stop the robot: Nav2 is (or is about to be) on a stale correction."""
        ctx = self.ctx
        wd = ctx.amcl_watchdog
        self._wd_state = "STALE"
        self._wd_started = now
        self._wd_attempt = 0
        ctx.amcl_recovering = True
        if wd.stale_arrivals > 0:
            how = (
                "%d correcoes chegaram com stamp antigo (ultima=%.2f)"
                % (wd.stale_arrivals, wd.last_tf_stamp or 0.0)
            )
        else:
            how = "nenhuma correcao nova chegou"
        sim_now = self._wd_sim_now
        self.get_logger().warning(
            "[AMCL] Vigia: map->odom com %.1f s de atraso (relogio=%.2f, stamp mais "
            "novo=%.2f, ultimo scan=%.2f [%.1f s atras], /amcl_pose=%.2f; %s; robo a "
            "%.2f m/s). Robo parado."
            % (
                wd.age(sim_now),
                sim_now,
                wd.newest_tf_stamp or 0.0,
                wd.last_scan_stamp or 0.0,
                wd.scan_age(sim_now),
                ctx.amcl_pose_stamp or 0.0,
                how,
                ctx.odom_speed,
            )
        )

    def _wd_begin_restart(self, now):
        ctx = self.ctx
        wd = ctx.amcl_watchdog
        self._wd_map_to_odom = wd.map_to_odom
        self.get_logger().warning(
            "[AMCL] Vigia: map->odom continua velha (%.1f s; ultimo scan %.1f s atras); "
            "reiniciando o AMCL." % (wd.age(self._wd_sim_now), wd.scan_age(self._wd_sim_now))
        )
        # Diagnostic: is AMCL's executor still answering services?
        if self.amcl_state_client.service_is_ready():
            self._wd_state_future = self.amcl_state_client.call_async(GetState.Request())
            self._wd_state_asked_at = now
        else:
            self.get_logger().warning("[AMCL] Vigia: servico /amcl/get_state indisponivel.")
        self._wd_start_attempt(now)

    def _wd_report_amcl_state(self, now):
        future = self._wd_state_future
        if future is None:
            return
        if future.done():
            reply = future.result()
            label = "?"
            if reply is not None:
                label = {
                    LifecycleState.PRIMARY_STATE_UNCONFIGURED: "unconfigured",
                    LifecycleState.PRIMARY_STATE_INACTIVE: "inactive",
                    LifecycleState.PRIMARY_STATE_ACTIVE: "active",
                    LifecycleState.PRIMARY_STATE_FINALIZED: "finalized",
                }.get(reply.current_state.id, reply.current_state.label)
            self.get_logger().info(
                "[AMCL] Vigia: estado do AMCL no congelamento = %s "
                "(respondeu em %.2f s)." % (label, now - self._wd_state_asked_at)
            )
            self._wd_state_future = None
        elif now - self._wd_state_asked_at > 3.0:
            self.get_logger().warning(
                "[AMCL] Vigia: AMCL nao respondeu ao get_state em 3 s "
                "(executor do AMCL possivelmente travado)."
            )
            self._wd_state_future = None

    def _wd_start_attempt(self, now):
        # Pause/resume (soft) first; then a full reset + startup.  Going
        # through the lifecycle manager keeps its bonds consistent: toggling
        # AMCL directly would break its bond and make the manager shut the
        # whole localization stack down.
        if self._wd_attempt == 0:
            self._wd_commands = ["PAUSE", "RESUME"]
        else:
            self._wd_commands = ["RESET", "STARTUP"]
        self._wd_send_command(now)

    def _wd_send_command(self, now):
        self._wd_state = "COMMAND"
        self._wd_phase_started = now
        self._wd_future = None
        if not self.manage_localization_client.service_is_ready():
            return  # handled as a failed command on the next step
        request = ManageLifecycleNodes.Request()
        request.command = getattr(ManageLifecycleNodes.Request, self._wd_commands[0])
        self._wd_future = self.manage_localization_client.call_async(request)

    def _wd_reseed_pose(self, now):
        ctx = self.ctx
        wd = ctx.amcl_watchdog
        pose = None
        if self._wd_map_to_odom is not None and ctx.odom_xy is not None:
            pose = compose(
                self._wd_map_to_odom, (ctx.odom_xy[0], ctx.odom_xy[1], ctx.odom_yaw)
            )
        # After activation AMCL resets itself to the configured HOME pose;
        # this overrides it with where the robot actually is.
        wd.reset()
        self._wd_tf_count_at_reseed = wd.tf_count
        self._wd_reseed = pose
        if pose is not None:
            self._publish_initial_pose(pose[0], pose[1], pose[2], cov_xy=0.10, cov_yaw=0.05)
            ctx.robot_xy = (pose[0], pose[1])
            ctx.robot_yaw = pose[2]
            ctx.last_amcl_xy = ctx.robot_xy
            ctx.last_amcl_time = now
            self.get_logger().info(
                "[AMCL] Vigia: AMCL re-semeado em (%.2f, %.2f, %.2f rad) "
                "= ultima correcao do AMCL + odometria." % pose
            )
        else:
            self.get_logger().warning(
                "[AMCL] Vigia: sem correcao anterior/odometria; AMCL fica com a "
                "pose inicial configurada."
            )
        self._wd_state = "VERIFY"
        self._wd_phase_started = now
        self._wd_fresh_ticks = 0

    def _wd_next_attempt(self, now, reason):
        self._wd_attempt += 1
        if self._wd_attempt < 2:
            self.get_logger().warning(
                "[AMCL] Vigia: %s; tentando reinicio completo (RESET + STARTUP)." % reason
            )
            self._wd_start_attempt(now)
            return
        self.get_logger().error(
            "[AMCL] Vigia: %s; reinicio do AMCL falhou. Missao retomada; "
            "nova tentativa em %.0f s." % (reason, self.amcl_watchdog_cooldown)
        )
        self._wd_finish(now, cooldown=self.amcl_watchdog_cooldown)

    def _wd_success(self, now):
        wd = self.ctx.amcl_watchdog
        drift = ""
        if self._wd_map_to_odom is not None and wd.map_to_odom is not None:
            old, new = self._wd_map_to_odom, wd.map_to_odom
            drift = " (map->odom mudou %.2f m / %.1f graus)" % (
                math.hypot(new[0] - old[0], new[1] - old[1]),
                math.degrees(abs(_angle_difference(new[2], old[2]))),
            )
        self.get_logger().info(
            "[AMCL] Vigia: map->odom em dia de novo apos %.1f s%s; "
            "retomando a missao." % (now - self._wd_started, drift)
        )
        self._wd_finish(now, cooldown=0.0)

    def _wd_finish(self, now, cooldown):
        ctx = self.ctx
        self._wd_state = "IDLE"
        self._wd_future = None
        self._wd_stale_ticks = 0
        self._wd_cooldown_until = now + cooldown
        ctx.amcl_recovering = False
        # Nav2 was cancelled by the guard: make NavigateToStation re-send it.
        ctx.recovery_resume_pending = True
        ctx.reset_progress()

    # ------------------------------------------------------------------
    # Nav2 watchdog
    # ------------------------------------------------------------------
    def _received_plan_cb(self, msg: Path):
        if not msg.poses:
            return
        p = msg.poses[0].pose.position
        self._nav_plan_start = (float(p.x), float(p.y))
        now = time.monotonic()
        if self._nav_bad_since is None and now - self._nav_last_transformed > 0.5:
            self._nav_bad_since = now

    def _transformed_plan_cb(self, msg: Path):
        self._nav_last_transformed = time.monotonic()
        self._nav_bad_since = None

    def _nav_watchdog_step(self, now):
        if not self.nav_watchdog_enabled:
            return
        ctx = self.ctx
        if self._nav_state == "IDLE":
            if self._nav_bad_since is None or now - self._nav_bad_since < self.nav_watchdog_timeout:
                return
            if (
                now < self._nav_cooldown_until
                or ctx.amcl_recovering
                or ctx.nav2.state not in (Nav2Bridge.ACCEPTING, Nav2Bridge.ACTIVE)
            ):
                self._nav_bad_since = None
                return
            self._nav_begin(now)
            return

        # COMMAND: RESET then STARTUP of the navigation lifecycle manager.
        future = self._nav_future
        if future is not None and not future.done():
            if now - self._nav_phase_started > 30.0:
                self._nav_finish(now, "o gerenciador de ciclo de vida do Nav2 nao respondeu")
            return
        reply = future.result() if future is not None else None
        command = self._nav_commands.pop(0)
        if reply is None or not reply.success:
            self._nav_finish(now, "comando %s do Nav2 falhou" % command)
            return
        self.get_logger().info("[NAV2] Vigia: %s da navegacao concluido." % command)
        if self._nav_commands:
            self._nav_send_command(now)
        else:
            self._nav_finish(now, None)

    def _nav_begin(self, now):
        ctx = self.ctx
        # Where does the plan start compared to where AMCL + odometry put the
        # robot?  Far away: planner_server lost map->odom; close: controller.
        where = "?"
        pose = None
        if ctx.odom_xy is not None:
            pose = ctx.amcl_watchdog.pose_in_map((ctx.odom_xy[0], ctx.odom_xy[1], ctx.odom_yaw))
        if pose is not None and self._nav_plan_start is not None:
            gap = math.hypot(self._nav_plan_start[0] - pose[0], self._nav_plan_start[1] - pose[1])
            where = "%.2f m (%s)" % (
                gap,
                "planner_server com pose velha" if gap > 1.0 else "controller sem map->odom",
            )
        self.get_logger().warning(
            "[NAV2] Vigia: o controller recebe planos mas nao consegue segui-los ha "
            "%.1f s (inicio do plano a %s do robo). Parando e reiniciando a navegacao."
            % (now - self._nav_bad_since, where)
        )
        self._nav_state = "COMMAND"
        self._nav_started = now
        self._nav_commands = ["RESET", "STARTUP"]
        ctx.nav_restarting = True
        ctx.nav2.cancel()
        ctx.stop_velocity()
        self._nav_send_command(now)

    def _nav_send_command(self, now):
        self._nav_phase_started = now
        self._nav_future = None
        if not self.manage_navigation_client.service_is_ready():
            return  # handled as a failed command on the next step
        request = ManageLifecycleNodes.Request()
        request.command = getattr(ManageLifecycleNodes.Request, self._nav_commands[0])
        self._nav_future = self.manage_navigation_client.call_async(request)

    def _nav_finish(self, now, error):
        ctx = self.ctx
        if error is None:
            self.get_logger().info(
                "[NAV2] Vigia: navegacao reiniciada em %.1f s; retomando a missao."
                % (now - self._nav_started)
            )
        else:
            self.get_logger().error(
                "[NAV2] Vigia: %s; missao retomada sem reinicio." % error
            )
        self._nav_state = "IDLE"
        self._nav_future = None
        self._nav_bad_since = None
        self._nav_cooldown_until = now + self.nav_watchdog_cooldown
        ctx.nav_restarting = False
        ctx.recovery_resume_pending = True
        ctx.reset_progress()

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
        self.nav_done_at = None
        self.retries = 0
        self.next_retry_at = 0.0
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
        self.recovery_started_at = 0.0
        self.recovery_start_odom = None
        self.recovery_spin = False
        self.recovering_until = 0.0
        self.restart_at = 0.0
        self.spin_until = 0.0
        self.timeout_recoveries = 0
        ctx.recovery_resume_pending = False
        ctx.replan_requested = False
        ctx.reset_progress()
        mission = ctx.mission or {}
        self.blocked = self.station in set(mission.get("blocked_stations") or [])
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
        ctx.send_command({"action": "navigate", "station": self.station})
        ctx.nav2.send(x, y, ctx.station_yaw(self.station))
        ctx.nav_goal_xy = (x, y)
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
            ctx.nav_goal_xy = None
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

        if ctx.replan_requested:
            ctx.replan_requested = False
            ctx.last_replan_request = time.monotonic()
            ctx.nav2.cancel()
            ctx.stop_velocity()
            self.nav_done_at = None
            ctx.reset_progress()
            self.log(
                "info",
                "Pose corrigida durante a navegacao; replanejando rota para %s.",
                self.station,
            )
            self._start_navigation()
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
        self.ctx.nav_goal_xy = None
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


class ObstacleEvasionGuard(RosBehaviour):
    """Step out of the way of a moving obstacle, in any phase of the mission.

    It wraps the whole mission flow, like ``PoseRecoveryGuard``, so the robot
    is protected while navigating, completing a task or waiting for the
    dynamic event.  When the LiDAR tracker predicts that a moving object will
    pass closer than the safety distance, the guard cancels Nav2, turns,
    drives the planned escape, waits until the object has passed and then
    lets the mission continue (an interrupted navigation goal is re-sent).
    """

    IDLE, ROTATE, MOVE, WAIT = range(4)

    def __init__(self, ctx: MissionContext, child):
        super().__init__("ObstacleEvasionGuard", ctx)
        self.child = child
        self.state = self.IDLE
        self.plan = None
        self.threat_hits = 0
        self.started_at = 0.0
        self.phase_started = 0.0
        self.last_xy = None
        self.path_length = 0.0
        self.safe_since = None
        self.replans = 0
        self.cooldown_until = 0.0

    def setup(self, **kwargs):
        self.child.setup(**kwargs)

    def update(self):
        if self.ctx.evasion_enabled:
            if self.state == self.IDLE:
                self._watch()
            if self.state != self.IDLE:
                self._step()
            if self.state != self.IDLE:
                return Status.RUNNING
        self.child.tick_once()
        return self.child.status

    def terminate(self, new_status):
        if self.state != self.IDLE:
            self.ctx.stop_velocity()
            self.state = self.IDLE
        self.child.terminate(new_status)

    def _watch(self):
        now = time.monotonic()
        threat = self.ctx.dynamic_threat()
        if threat is None:
            self.threat_hits = 0
            return
        # After an evasion Nav2 gets a few seconds to make progress; only an
        # imminent collision may interrupt it again.
        _, t_hit, d_hit, safe = threat
        if now < self.cooldown_until and not (t_hit < 2.0 and d_hit < safe - 0.15):
            self.threat_hits = 0
            return
        # Two consecutive ticks filter out a single noisy velocity estimate.
        self.threat_hits += 1
        if self.threat_hits < 2:
            return
        self.threat_hits = 0
        self.ctx.nav2.cancel()
        self.ctx.stop_velocity()
        self.started_at = now
        self.replans = 0
        self._begin(threat, now)

    def _begin(self, threat, now):
        ctx = self.ctx
        track, t_hit, d_hit, safe = threat
        distance = math.hypot(track.x - ctx.odom_xy[0], track.y - ctx.odom_xy[1])
        self.plan = ctx.plan_evasion(track, safe)
        self.safe_since = None
        self.phase_started = now
        if self.plan is None:
            self.state = self.WAIT
            self.log(
                "warning",
                "[OBSTACULO] Objeto movel a %.2f m (%.2f m/s) deve passar a "
                "%.2f m em %.1f s; nenhuma fuga melhora a folga, parado aguardando."
                % (distance, track.speed, d_hit, t_hit),
            )
            return
        if self.plan.is_arc:
            self._start_move(now)
        else:
            self.state = self.ROTATE
        self.log(
            "warning",
            "[OBSTACULO] Objeto movel a %.2f m (%.2f m/s) deve passar a %.2f m "
            "em %.1f s; afastando %.2f m %s%s (folga prevista %.2f m, parado %.2f m)."
            % (
                distance,
                track.speed,
                d_hit,
                t_hit,
                self.plan.distance,
                "de re" if self.plan.reverse else "de frente",
                " em arco" if self.plan.is_arc else "",
                self.plan.predicted_min,
                self.plan.stay_min,
            ),
        )

    def _start_move(self, now):
        self.state = self.MOVE
        self.last_xy = self.ctx.odom_xy
        self.path_length = 0.0
        self.phase_started = now

    def _step(self):
        ctx = self.ctx
        now = time.monotonic()
        if self.state == self.ROTATE:
            error = wrap_angle(self.plan.facing - ctx.odom_yaw)
            if abs(error) < 0.12 or now - self.phase_started > 4.0:
                ctx.stop_velocity()
                self._start_move(now)
                return
            turn = max(-ctx.evasion_angular_speed, min(ctx.evasion_angular_speed, 2.0 * error))
            if abs(turn) < 0.3:
                turn = math.copysign(0.3, turn)
            ctx.send_velocity(0.0, turn)
            return

        if self.state == self.MOVE:
            self.path_length += math.hypot(
                ctx.odom_xy[0] - self.last_xy[0], ctx.odom_xy[1] - self.last_xy[1]
            )
            self.last_xy = ctx.odom_xy
            ahead = ctx.clearance(math.pi if self.plan.reverse else 0.0)
            time_limit = self.plan.distance / max(ctx.evasion_linear_speed, 0.05) + 2.0
            if (
                self.path_length >= self.plan.distance
                or ahead < ctx.robot_radius + 0.10
                or now - self.phase_started > time_limit
            ):
                ctx.stop_velocity()
                self.state = self.WAIT
                self.phase_started = now
                self.safe_since = None
                return
            speed = -ctx.evasion_linear_speed if self.plan.reverse else ctx.evasion_linear_speed
            if self.plan.is_arc:
                ctx.send_velocity(speed, self.plan.turn_rate)
            else:
                error = wrap_angle(self.plan.facing - ctx.odom_yaw)
                ctx.send_velocity(speed, max(-0.6, min(0.6, 1.5 * error)))
            return

        # WAIT: stand still until the object has passed.
        ctx.stop_velocity()
        threat = ctx.dynamic_threat()
        if threat is None:
            if self.safe_since is None:
                self.safe_since = now
            if now - self.safe_since >= 1.0 and now - self.phase_started >= 1.0:
                self._finish("caminho livre", now)
                return
        else:
            self.safe_since = None
            _, t_hit, d_hit, safe = threat
            # Still on a collision course despite the first manoeuvre (the
            # object changed direction or the escape was cut short).
            if (
                t_hit < 2.0
                and d_hit < safe - 0.25
                and self.replans < 2
                and now - self.phase_started > 0.5
            ):
                self.replans += 1
                self._begin(threat, now)
                return
        if now - self.started_at > ctx.evasion_max_wait:
            self._finish("tempo maximo de espera atingido", now)

    def _finish(self, reason, now):
        self.ctx.stop_velocity()
        self.state = self.IDLE
        self.cooldown_until = now + 3.0
        # Makes NavigateToStation re-send its goal (Nav2 was cancelled).
        self.ctx.recovery_resume_pending = True
        self.log(
            "info",
            "[OBSTACULO] %s apos %.1f s de desvio; retomando a missao."
            % (reason.capitalize(), now - self.started_at),
        )


class AmclWatchdogGuard(RosBehaviour):
    """Hold the mission still while the node restarts AMCL or Nav2.

    The restart itself runs in ``TaskPlannerNode._amcl_watchdog_step`` (a
    timer), so it continues even while ``ObstacleEvasionGuard`` (outside this
    guard) is moving the robot out of a cart's way; evasion only uses the odom
    frame and keeps working without AMCL.
    """

    def __init__(self, ctx: MissionContext, child):
        super().__init__("AmclWatchdogGuard", ctx)
        self.child = child
        self.paused = False

    def setup(self, **kwargs):
        self.child.setup(**kwargs)

    def update(self):
        if self.ctx.amcl_recovering or self.ctx.nav_restarting:
            if not self.paused:
                self.paused = True
                self.ctx.nav2.cancel()
            self.ctx.stop_velocity()
            return Status.RUNNING
        self.paused = False
        self.child.tick_once()
        return self.child.status

    def terminate(self, new_status):
        self.paused = False
        self.child.terminate(new_status)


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
    # Obstacle evasion is outermost: getting out of a cart's way matters more
    # than restarting AMCL or finishing a pose recovery (both resume
    # afterwards).  A frozen AMCL pauses everything below it.
    guarded_flow = ObstacleEvasionGuard(
        ctx, AmclWatchdogGuard(ctx, PoseRecoveryGuard(ctx, mission_flow))
    )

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
