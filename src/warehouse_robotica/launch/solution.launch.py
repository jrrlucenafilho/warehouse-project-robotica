"""One-command demo: warehouse + differential robot + Nav2 + task planner.

Examples
--------
    ros2 launch warehouse_robotica solution.launch.py
    ros2 launch warehouse_robotica solution.launch.py headless:=true
    ros2 launch warehouse_robotica solution.launch.py launch_arena:=false
    ros2 launch warehouse_robotica solution.launch.py dynamic_event_delay_sec:=30.0
    ros2 launch warehouse_robotica solution.launch.py mode:=demo

``mode:=full`` (default) runs the graded mission (T1-T7, 30 points) using the
values in ``challenge.yaml``.  ``mode:=demo`` keeps the same file but disables
the dynamic event (T1-T5, 21 points), which is the short version of the
teacher's video.  The challenge package is never modified: the mode is
forwarded to ``arena.launch.py`` through its ``enable_dynamic_event`` argument.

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
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


def _default_map():
    aws_share = get_package_share_directory("aws_robomaker_small_warehouse_world")
    maps_dir = os.path.join(aws_share, "maps")
    for candidate in ("005", "002"):
        path = os.path.join(maps_dir, candidate, "map.yaml")
        if os.path.isfile(path):
            return path
    return os.path.join(maps_dir, "005", "map.yaml")


def _arena_include(context, *args, **kwargs):
    """Build the arena include, mapping ``mode`` to the challenge event toggle."""
    mode = context.perform_substitution(LaunchConfiguration("mode")).strip().lower()
    if mode not in ("full", "demo"):
        raise RuntimeError(
            "mode invalido: %r (use 'full' para T1-T7/30 pontos ou 'demo' "
            "para T1-T5/21 pontos)" % mode
        )

    challenge_share = get_package_share_directory("warehouse_task_challenge")
    label = (
        "T1-T7, 30 pontos"
        if mode == "full"
        else "T1-T5, 21 pontos, evento dinamico desligado"
    )

    arena = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(challenge_share, "launch", "arena.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("launch_arena")),
        launch_arguments={
            "config_file": LaunchConfiguration("challenge_config_file"),
            "robot_name": LaunchConfiguration("robot_name"),
            "headless": LaunchConfiguration("headless"),
            "start_rviz": "False",
            "arrival_tolerance": LaunchConfiguration("arrival_tolerance"),
            "max_time_sec": LaunchConfiguration("max_time_sec"),
            "dynamic_event_delay_sec": LaunchConfiguration("dynamic_event_delay_sec"),
            # Empty keeps dynamic_event.enabled from challenge.yaml.
            "enable_dynamic_event": "" if mode == "full" else "false",
            # Gazebo markers (signs and objective ring) only; the evaluator
            # scores by pose either way.  Empty keeps challenge.yaml.
            "visual_debug": LaunchConfiguration("visual_debug"),
        }.items(),
    )
    return [LogInfo(msg="Modo da prova: %s (%s)" % (mode, label)), arena]


def generate_launch_description():
    challenge_share = get_package_share_directory("warehouse_task_challenge")
    pkg_share = get_package_share_directory("warehouse_robotica")

    robot_name = LaunchConfiguration("robot_name")
    # Keep the simulation clock explicit for the robot, Nav2 and planner.
    sim_time = LaunchConfiguration("sim_time")
    # Separate name: the arena include sets start_rviz:=False globally, so
    # reusing that name would silently disable our RViz.
    show_rviz = LaunchConfiguration("show_rviz")

    arena = OpaqueFunction(function=_arena_include)

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "robot.launch.py")
        ),
        launch_arguments={
            "robot_name": robot_name,
            "robot_model": LaunchConfiguration("robot_model"),
            "x": LaunchConfiguration("x"),
            "y": LaunchConfiguration("y"),
            "z": LaunchConfiguration("z"),
            "yaw": LaunchConfiguration("yaw"),
            "use_sim_time": sim_time,
        }.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "nav2.launch.py")
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "robot_model": LaunchConfiguration("robot_model"),
            "params_file": LaunchConfiguration("nav2_params_file"),
            "use_sim_time": sim_time,
            "autostart": "true",
            # Only the AMCL logger changes level; the rest of Nav2 stays at info.
            "log_level": ["amcl:=", LaunchConfiguration("amcl_log_level")],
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
                "use_sim_time": sim_time,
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
        condition=IfCondition(show_rviz),
    )

    rqt_console = Node(
        package="rqt_console",
        executable="rqt_console",
        name="rqt_console",
        output="screen",
        condition=IfCondition(LaunchConfiguration("show_rqt_console")),
    )

    startup_supervisor = Node(
        package="warehouse_robotica",
        executable="startup_supervisor",
        name="startup_supervisor",
        output="screen",
        parameters=[
            {
                "use_sim_time": sim_time,
                "timeout_sec": 90.0,
                "startup_x": ParameterValue(
                    LaunchConfiguration("x"), value_type=float
                ),
                "startup_y": ParameterValue(
                    LaunchConfiguration("y"), value_type=float
                ),
                "startup_yaw": ParameterValue(
                    LaunchConfiguration("yaw"), value_type=float
                ),
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_model", default_value="circular", choices=["circular", "box"],
                description="Geometria do robo e perfil Nav2 correspondente",
            ),
            DeclareLaunchArgument("robot_name", default_value="student_robot"),
            DeclareLaunchArgument(
                "mode",
                default_value="full",
                description=(
                    "full = prova completa (T1-T7, 30 pontos); "
                    "demo = T1-T5, 21 pontos (evento dinamico desligado)"
                ),
            ),
            DeclareLaunchArgument(
                "challenge_config_file",
                default_value=os.path.join(challenge_share, "config", "challenge.yaml"),
                description="Configuracao da arena; caminhos JSON relativos ao YAML",
            ),
            DeclareLaunchArgument("launch_arena", default_value="true"),
            DeclareLaunchArgument("headless", default_value="False"),
            DeclareLaunchArgument("show_rviz", default_value="True"),
            DeclareLaunchArgument("show_rqt_console", default_value="True"),
            DeclareLaunchArgument("sim_time", default_value="true"),
            DeclareLaunchArgument("auto_start", default_value="true"),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("z", default_value="0.02"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            DeclareLaunchArgument("map", default_value=_default_map()),
            # AMCL log level; amcl_log_level:=debug logs every filter update
            # (useful to investigate localization, but costs CPU/terminal I/O).
            DeclareLaunchArgument("amcl_log_level", default_value="info"),
            DeclareLaunchArgument(
                "visual_debug",
                default_value="",
                description="false: no Gazebo markers (signs/ring); empty: challenge.yaml",
            ),
            DeclareLaunchArgument(
                "nav2_params_file",
                default_value=PathJoinSubstitution([
                    pkg_share, "config", PythonExpression([
                        "'nav2_box_params.yaml' if '", LaunchConfiguration("robot_model"),
                        "' == 'box' else 'nav2_params.yaml'",
                    ]),
                ]),
            ),
            # Empty overrides preserve the values selected in challenge.yaml.
            DeclareLaunchArgument("arrival_tolerance", default_value=""),
            DeclareLaunchArgument("max_time_sec", default_value=""),
            DeclareLaunchArgument("dynamic_event_delay_sec", default_value=""),
            # Gazebo, RViz and rqt_console start together.
            rviz,
            rqt_console,
            arena,
            # Gazebo needs a few seconds before /spawn_entity exists; the spawn
            # node waits for the service anyway, so a short delay is enough.
            TimerAction(period=3.0, actions=[robot]),
            TimerAction(period=12.0, actions=[nav2]),
            TimerAction(period=16.0, actions=[planner]),
            # Runs after Nav2 has had a chance to configure itself.  If the
            # lifecycle manager stalls on map_server/amcl (a known intermittent
            # failure that leaves RViz empty and the mission without a pose),
            # this forces them active and publishes the known HOME pose.
            TimerAction(period=22.0, actions=[startup_supervisor]),
        ]
    )
