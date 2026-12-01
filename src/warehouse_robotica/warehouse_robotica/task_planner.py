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
from typing import Dict, List, Optional

import py_trees
import rclpy
from action_msgs.msg import GoalStatus
from gazebo_msgs.msg import ContactsState
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger

from warehouse_robotica.planner import (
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

        future = self.client.send_goal_async(goal)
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
        self.last_relocalize = 0.0
        self.relocalize_count = 0
        self.broad_initial_pose_sent = False
        self.last_bump_time = 0.0
        self.last_progress_xy = None
        self.last_progress_time = 0.0

        self.auto_start = bool(node.get_parameter("auto_start").value)
        self.startup_delay = float(node.get_parameter("startup_delay_sec").value)
        self.navigate_timeout = float(node.get_parameter("navigate_timeout_sec").value)
        self.complete_timeout = float(node.get_parameter("complete_timeout_sec").value)
        self.plan_timeout = float(node.get_parameter("plan_timeout_sec").value)
        self.arrival_grace = float(node.get_parameter("arrival_grace_sec").value)
        self.max_nav_retries = int(node.get_parameter("max_navigation_retries").value)
        self.max_plan_retries = int(node.get_parameter("max_plan_retries").value)
        self.require_nav2 = bool(node.get_parameter("require_nav2").value)
        self.lidar_stop_enabled = bool(node.get_parameter("lidar_stop_enabled").value)
        self.lidar_stop_distance = float(node.get_parameter("lidar_stop_distance").value)
        self.relocalize_cooldown = float(node.get_parameter("relocalize_cooldown_sec").value)
        self.bumper_enabled = bool(node.get_parameter("bumper_enabled").value)
        self.bumper_window = float(node.get_parameter("bumper_window_sec").value)
        self.stuck_timeout = float(node.get_parameter("stuck_timeout_sec").value)
        self.backup_time = float(node.get_parameter("backup_time_sec").value)
        self.backup_speed = float(node.get_parameter("backup_speed").value)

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

    def lidar_obstacle_close(self) -> bool:
        return self.lidar_stop_enabled and self.scan_min_front < self.lidar_stop_distance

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
        # only clear the costmaps and let the station-landmark reset (on
        # ARRIVED) anchor AMCL.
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

    def bumper_recent(self) -> bool:
        return (
            self.bumper_enabled
            and self.last_bump_time > 0.0
            and time.monotonic() - self.last_bump_time < self.bumper_window
        )

    def is_stuck(self) -> bool:
        return (
            self.last_progress_time > 0.0
            and time.monotonic() - self.last_progress_time > self.stuck_timeout
        )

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
        self.declare_parameter("navigate_timeout_sec", 90.0)
        self.declare_parameter("complete_timeout_sec", 10.0)
        self.declare_parameter("plan_timeout_sec", 10.0)
        self.declare_parameter("arrival_grace_sec", 3.0)
        self.declare_parameter("max_navigation_retries", 3)
        self.declare_parameter("max_plan_retries", 3)
        self.declare_parameter("require_nav2", True)
        self.declare_parameter("nav2_action", "navigate_to_pose")
        self.declare_parameter("station_yaws", "{}")
        self.declare_parameter("lidar_stop_enabled", True)
        self.declare_parameter("lidar_stop_distance", 0.45)
        self.declare_parameter("relocalize_cooldown_sec", 8.0)
        self.declare_parameter("bumper_enabled", True)
        self.declare_parameter("bumper_window_sec", 2.0)
        self.declare_parameter("stuck_timeout_sec", 8.0)
        self.declare_parameter("backup_time_sec", 1.2)
        self.declare_parameter("backup_speed", -0.15)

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
        self.create_subscription(ContactsState, "/bumper", self._bumper_cb, 10)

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
            # The robot is confirmed at a known landmark.  Resetting AMCL to
            # the station center prevents shelf-row aliasing after a cart push.
            self._reset_amcl_to_station(station)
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

    def _amcl_pose_cb(self, msg: PoseWithCovarianceStamped):
        pose = msg.pose.pose
        self.ctx.robot_xy = (float(pose.position.x), float(pose.position.y))
        self.ctx.robot_yaw = _quaternion_to_yaw(pose.orientation)
        self.ctx.note_progress()
        if not self.ctx.broad_initial_pose_sent:
            self.ctx.broad_initial_pose_sent = True
            # Broad initial particle cloud around HOME, then let AMCL
            # converge with the LiDAR and the station landmark resets.
            self._publish_initial_pose(0.0, 0.0, 0.0, cov_xy=0.5, cov_yaw=0.25)

    def _bumper_cb(self, msg: ContactsState):
        if not self.ctx.bumper_enabled or not msg.states:
            return
        self.ctx.last_bump_time = time.monotonic()
        names = [state.collision1_name for state in msg.states[:2]]
        self.get_logger().warning("[MISSAO] Impacto detectado pelo bumper: %s" % names)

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

    def _reset_amcl_to_station(self, station_name):
        if not station_name or not self.ctx.mission:
            return
        station = (self.ctx.mission.get("stations") or {}).get(station_name)
        if station is None:
            return
        self._publish_initial_pose(
            float(station["x"]),
            float(station["y"]),
            self.ctx.station_yaw(station_name),
            cov_xy=0.25,
            cov_yaw=0.10,
        )
        self.get_logger().info(
            "[MISSAO] AMCL reset para a estacao %s (%.2f, %.2f)."
            % (station_name, float(station["x"]), float(station["y"]))
        )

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
            self.order, self.cost = optimal_order(ctx.mission, ctx.robot_xy)
            if not self.order:
                self.log("warning", "Nenhuma tarefa pendente no plano inicial.")
                ctx.initial_plan_accepted = True
                ctx.plan = []
                return Status.SUCCESS
            ratio = route_ratio(ctx.mission, self.order, ctx.robot_xy)
            self.log(
                "info",
                "Plano inicial otimo: %s (%.2f m, ratio previsto %.3f)",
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
            self.order, self.cost = optimal_order(ctx.mission, ctx.robot_xy)
            ratio = route_ratio(ctx.mission, self.order, ctx.robot_xy) if self.order else 1.0
            self.log(
                "info",
                "Plano dinamico otimo: %s (%.2f m, ratio previsto %.3f)",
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
        self.paused = False
        self.pause_started = 0.0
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
        self.paused = False
        self.pause_started = 0.0
        self.recovering_until = 0.0
        self.restart_at = 0.0
        self.spin_until = 0.0
        self.timeout_recoveries = 0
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

        if self.paused:
            self.paused = False
            self.start_time += time.monotonic() - self.pause_started
            ctx.reset_progress()
            self.log("info", "Caminho livre; retomando navegacao para %s." % self.station)
            self._start_navigation()
            return Status.RUNNING

        if ctx.bumper_recent() and self.recovering_until <= 0.0:
            ctx.last_bump_time = 0.0
            ctx.nav2.cancel()
            ctx.stop_velocity()
            self.start_time = time.monotonic()
            self.nav_done_at = None
            self.recovering_until = time.monotonic() + ctx.backup_time
            self.relocalize_after_backup = True
            ctx.reset_progress()
            self.log(
                "warning",
                "[MISSAO] Bumper acionado; recuando e relocalizando globalmente."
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
                ctx.send_velocity(ctx.backup_speed, 0.0)
                return Status.RUNNING
            ctx.stop_velocity()
            self.recovering_until = 0.0
            self.start_time = time.monotonic()
            self.nav_done_at = None
            ctx.reset_progress()
            if self.relocalize_after_backup:
                self.relocalize_after_backup = False
                ctx.node.reinitialize_global_localization()
                self.restart_at = time.monotonic() + 2.0
                self.log(
                    "info",
                    "Recuperacao fisica concluida; aguardando AMCL global."
                )
                return Status.RUNNING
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

        # Planning and the timer start immediately, but physical execution must
        # wait for the Nav2 action server (the planning points are secured even
        # if Nav2 takes a long time to activate).
        if ctx.require_nav2 and not ctx.nav2.ready():
            return Status.RUNNING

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

    root = py_trees.composites.Sequence("WarehouseMission", memory=True)
    root.add_children(
        [
            WaitForSystem(ctx),
            StartChallenge(ctx),
            mission_flow,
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
