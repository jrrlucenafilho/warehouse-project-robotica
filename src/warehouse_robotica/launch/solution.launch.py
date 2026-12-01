"""One-command demo: warehouse + differential robot + Nav2 + task planner.

Examples
--------
    ros2 launch warehouse_robotica solution.launch.py
    ros2 launch warehouse_robotica solution.launch.py headless:=true
    ros2 launch warehouse_robotica solution.launch.py launch_arena:=false
    ros2 launch warehouse_robotica solution.launch.py dynamic_event_delay_sec:=30.0

When ``launch_arena:=true`` (default) the original ``arena.launch.py`` from
``warehouse_task_challenge`` is included unchanged.  Use ``launch_arena:=false``
if the evaluator/Gazebo is already running, for example when the instructor
starts the challenge manually.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_map():
    aws_share = get_package_share_directory("aws_robomaker_small_warehouse_world")
    maps_dir = os.path.join(aws_share, "maps")
    for candidate in ("005", "002"):
        path = os.path.join(maps_dir, candidate, "map.yaml")
        if os.path.isfile(path):
            return path
    return os.path.join(maps_dir, "005", "map.yaml")


def generate_launch_description():
    challenge_share = get_package_share_directory("warehouse_task_challenge")
    pkg_share = get_package_share_directory("warehouse_robotica")

    robot_name = LaunchConfiguration("robot_name")
    use_sim_time = LaunchConfiguration("use_sim_time")
    start_rviz = LaunchConfiguration("start_rviz")

    arena = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(challenge_share, "launch", "arena.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("launch_arena")),
        launch_arguments={
            "robot_name": robot_name,
            "headless": LaunchConfiguration("headless"),
            "start_rviz": "False",
            "arrival_tolerance": LaunchConfiguration("arrival_tolerance"),
            "max_time_sec": LaunchConfiguration("max_time_sec"),
            "dynamic_event_delay_sec": LaunchConfiguration("dynamic_event_delay_sec"),
        }.items(),
    )

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "robot.launch.py")
        ),
        launch_arguments={
            "robot_name": robot_name,
            "x": LaunchConfiguration("x"),
            "y": LaunchConfiguration("y"),
            "z": LaunchConfiguration("z"),
            "yaw": LaunchConfiguration("yaw"),
            "use_sim_time": use_sim_time,
        }.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "nav2.launch.py")
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
            "use_sim_time": use_sim_time,
            "autostart": "true",
        }.items(),
    )

    planner = Node(
        package="warehouse_robotica",
        executable="task_planner",
        name="warehouse_task_planner",
        output="screen",
        parameters=[
            {
                "robot_name": robot_name,
                "auto_start": LaunchConfiguration("auto_start"),
                "use_sim_time": use_sim_time,
                "nav2_action": "navigate_to_pose",
            }
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="warehouse_rviz",
        output="screen",
        arguments=["-d", os.path.join(pkg_share, "rviz", "solution.rviz")],
        condition=IfCondition(start_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_name", default_value="student_robot"),
            DeclareLaunchArgument("launch_arena", default_value="true"),
            DeclareLaunchArgument("headless", default_value="False"),
            DeclareLaunchArgument("start_rviz", default_value="True"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("auto_start", default_value="true"),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("z", default_value="0.02"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            DeclareLaunchArgument("map", default_value=_default_map()),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(pkg_share, "config", "nav2_params.yaml"),
            ),
            DeclareLaunchArgument("arrival_tolerance", default_value="0.65"),
            DeclareLaunchArgument("max_time_sec", default_value="600.0"),
            DeclareLaunchArgument("dynamic_event_delay_sec", default_value="45.0"),
            arena,
            # Gazebo needs a few seconds before /spawn_entity exists; the spawn
            # node waits for the service anyway, so a short delay is enough.
            TimerAction(period=3.0, actions=[robot]),
            TimerAction(period=8.0, actions=[nav2]),
            TimerAction(period=12.0, actions=[planner]),
            TimerAction(period=14.0, actions=[rviz]),
        ]
    )
