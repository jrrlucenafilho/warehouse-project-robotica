#!/usr/bin/env python3
"""Print the complete TF tree as ASCII.

Usage (with the simulation running):

    ros2 run warehouse_robotica tf_tree
    ros2 run warehouse_robotica tf_tree --ros-args -p duration_sec:=5.0

It listens to /tf and /tf_static for a few seconds and prints every frame,
its parent and its children starting from the roots (``map``/``odom``).
"""

import time

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None


def _load_frames(buffer):
    """Return ``(parents, children)`` for every known frame.

    ``tf2_ros`` exposes the frames as YAML with a ``parent`` field but no
    children list, so the children map is built from the parents.  Parents
    that only appear as a parent (``map``) are added as roots.
    """
    raw = buffer.all_frames_as_yaml()
    if not raw:
        return {}, {}
    data = yaml.safe_load(raw) if yaml is not None else None
    if not isinstance(data, dict):
        return {}, {}

    parents = {}
    for name, info in data.items():
        parent = ""
        if isinstance(info, dict):
            parent = str(info.get("parent") or "")
        parents[str(name)] = parent
    for parent in list(parents.values()):
        if parent and parent not in parents:
            parents[parent] = ""

    children = {}
    for name, parent in parents.items():
        children.setdefault(parent, []).append(name)
    return parents, children


def _print_tree(children, root):
    print(root)

    def walk(frame, prefix):
        kids = sorted(set(children.get(frame, [])))
        for index, child in enumerate(kids):
            last = index == len(kids) - 1
            branch = "└── " if last else "├── "
            print(prefix + branch + child)
            walk(child, prefix + ("    " if last else "│   "))

    walk(root, "")


def main(args=None):
    rclpy.init(args=args)
    node = Node("tf_tree")
    node.declare_parameter("duration_sec", 4.0)
    duration = float(node.get_parameter("duration_sec").value)

    buffer = Buffer()
    TransformListener(buffer, node)

    node.get_logger().info(
        "Ouvindo /tf e /tf_static por %.1f s..." % duration
    )
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    parents, children = _load_frames(buffer)
    if not parents:
        node.get_logger().error(
            "Nenhum TF recebido. A simulação está rodando? "
            "(ros2 launch warehouse_robotica solution.launch.py ...)"
        )
        node.destroy_node()
        rclpy.shutdown()
        return 1

    roots = sorted(
        name
        for name, parent in parents.items()
        if not parent or parent not in parents
    )
    if not roots:
        roots = sorted(children.get("", []))

    print("")
    print("TF tree (%d frames)" % len(parents))
    print("")
    for root in roots:
        _print_tree(children, root)
        print("")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
