#!/usr/bin/env python3
"""Startup watchdog for the localization stack.

The Nav2 lifecycle manager occasionally stalls while configuring
``map_server`` (it logs "Configuring map_server" and then never activates it).
The node itself is healthy: a manual ``ros2 lifecycle set /map_server
configure`` succeeds immediately.  When that happens there is no ``map``
frame, RViz stays empty and AMCL never publishes a pose, so the mission waits
forever or starts from a global-localization guess.

This node runs once, shortly after the stack is up, and makes sure that
``map_server`` and ``amcl`` reach the ``active`` state.  Because the robot is
always spawned in HOME (0, 0, 0) and the mission cannot start before a pose is
available, it is also safe to publish the known initial pose here.  That keeps
the particle filter from wandering in global localization during the first
seconds of the run.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import Odometry
from rclpy.node import Node


# Activation order mirrors nav2_bringup: a node that starts a server must be
# active before the node that connects to it.
LOCALIZATION_NODES = ["map_server", "amcl"]
NAV2_NODES = [
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
]


TRANSITION_IDS = {
    "configure": Transition.TRANSITION_CONFIGURE,
    "activate": Transition.TRANSITION_ACTIVATE,
    "cleanup": Transition.TRANSITION_CLEANUP,
}

STATE_NAMES = {
    State.PRIMARY_STATE_UNKNOWN: "unknown",
    State.PRIMARY_STATE_UNCONFIGURED: "unconfigured",
    State.PRIMARY_STATE_INACTIVE: "inactive",
    State.PRIMARY_STATE_ACTIVE: "active",
    State.PRIMARY_STATE_FINALIZED: "finalized",
}


def _call(node, client, request, timeout_sec=4.0):
    """Send one service request and wait for its reply."""
    future = client.call_async(request)
    deadline = time.monotonic() + timeout_sec
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not future.done():
        return None
    return future.result()


def _get_state(node, name):
    client = node.create_client(GetState, "/%s/get_state" % name)
    if not client.wait_for_service(timeout_sec=2.0):
        return None
    reply = _call(node, client, GetState.Request())
    if reply is None:
        return None
    return STATE_NAMES.get(reply.current_state.id, str(reply.current_state.id))


def _change_state(node, name, transition):
    client = node.create_client(ChangeState, "/%s/change_state" % name)
    if not client.wait_for_service(timeout_sec=2.0):
        return False
    request = ChangeState.Request()
    request.transition.id = TRANSITION_IDS[transition]
    reply = _call(node, client, request, timeout_sec=6.0)
    return bool(reply is not None and reply.success)


def _ensure_active(node, name):
    state = _get_state(node, name)
    if state is None:
        node.get_logger().debug(
            "[STARTUP] %s: servico de ciclo de vida indisponivel." % name
        )
        return False
    if state == "active":
        return True
    if state in ("unconfigured", "unknown", "finalized"):
        node.get_logger().warning(
            "[STARTUP] %s esta '%s'; forçando configure." % (name, state)
        )
        _change_state(node, name, "configure")
        state = _get_state(node, name)
    if state == "inactive":
        node.get_logger().warning(
            "[STARTUP] %s esta 'inactive'; forçando activate." % name
        )
        _change_state(node, name, "activate")
        state = _get_state(node, name)
    if state == "active":
        node.get_logger().info("[STARTUP] %s ativo." % name)
        return True
    node.get_logger().error("[STARTUP] %s continua em '%s'." % (name, state))
    return False


def _robot_moved(node, tolerance=0.15, timeout_sec=3.0):
    """True when odometry shows the robot has already left its spawn pose.

    AMCL starts with ``set_initial_pose: true``, so the planner can start the
    mission before this node runs.  Re-publishing HOME after the robot has
    driven off resets AMCL to a wrong pose (about 1 m behind), which is the
    false "impact" seen a few seconds into many runs and can send the pose
    recovery into the wrong (identical) shelf row.
    """
    latest = {}

    def on_odom(msg):
        latest["xy"] = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    sub = node.create_subscription(Odometry, "/odom", on_odom, 10)
    deadline = time.monotonic() + timeout_sec
    while "xy" not in latest and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    if "xy" not in latest:
        return False  # no odometry: keep the original behaviour
    return math.hypot(*latest["xy"]) > tolerance


def _publish_initial_pose(node, x, y, yaw):
    if _robot_moved(node):
        node.get_logger().info(
            "[STARTUP] Robo ja saiu de HOME (missao em andamento); "
            "pose inicial nao republicada para nao deslocar o AMCL."
        )
        return
    publisher = node.create_publisher(
        PoseWithCovarianceStamped, "/initialpose", 10
    )
    deadline = time.monotonic() + 3.0
    while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
    msg.pose.covariance[0] = 0.25
    msg.pose.covariance[7] = 0.25
    msg.pose.covariance[35] = 0.05
    for _ in range(3):
        publisher.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.2)
    node.get_logger().info(
        "[STARTUP] Pose inicial publicada em (%.2f, %.2f, %.2f rad)." % (x, y, yaw)
    )


def main(args=None):
    rclpy.init(args=args)
    node = Node("startup_supervisor")
    node.declare_parameter("timeout_sec", 120.0)
    node.declare_parameter("period_sec", 3.0)
    node.declare_parameter("ensure_nav2", True)
    node.declare_parameter("startup_x", 0.0)
    node.declare_parameter("startup_y", 0.0)
    node.declare_parameter("startup_yaw", 0.0)
    timeout = float(node.get_parameter("timeout_sec").value)
    period = float(node.get_parameter("period_sec").value)
    ensure_nav2 = bool(node.get_parameter("ensure_nav2").value)
    x = float(node.get_parameter("startup_x").value)
    y = float(node.get_parameter("startup_y").value)
    yaw = float(node.get_parameter("startup_yaw").value)

    targets = list(LOCALIZATION_NODES)
    if ensure_nav2:
        targets += NAV2_NODES

    deadline = time.monotonic() + timeout
    ready = False
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        all_ok = True
        for name in targets:
            if not _ensure_active(node, name):
                all_ok = False
        if all_ok:
            ready = True
            break
        rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(period)

    if ready:
        _publish_initial_pose(node, x, y, yaw)
    else:
        node.get_logger().error(
            "[STARTUP] Nao foi possivel ativar toda a pilha em %.0f s." % timeout
        )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
