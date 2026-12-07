"""Bring up Nav2 (AMCL + navigation) with the warehouse map and parameters."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression


def _default_map():
    aws_share = get_package_share_directory("aws_robomaker_small_warehouse_world")
    maps_dir = os.path.join(aws_share, "maps")
    for candidate in ("005", "002"):
        path = os.path.join(maps_dir, candidate, "map.yaml")
        if os.path.isfile(path):
            return path
    return os.path.join(maps_dir, "005", "map.yaml")


def generate_launch_description():
    pkg_share = get_package_share_directory("warehouse_robotica")
    nav2_share = get_package_share_directory("nav2_bringup")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_model", default_value="circular", choices=["circular", "box"],
                description="Geometria do robo e perfil Nav2 correspondente",
            ),
            DeclareLaunchArgument(
                "map",
                default_value=_default_map(),
                description="Map YAML (AWS warehouse maps/005 by default)",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=PathJoinSubstitution([
                    pkg_share, "config", PythonExpression([
                        "'nav2_box_params.yaml' if '", LaunchConfiguration("robot_model"),
                        "' == 'box' else 'nav2_params.yaml'",
                    ]),
                ]),
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("autostart", default_value="true"),
            # Passed to every Nav2 node as --log-level; a "<logger>:=<level>"
            # value raises only that logger (e.g. "amcl:=debug").
            DeclareLaunchArgument("log_level", default_value="info"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_share, "launch", "bringup_launch.py")
                ),
                launch_arguments={
                    "map": LaunchConfiguration("map"),
                    "params_file": LaunchConfiguration("params_file"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "autostart": LaunchConfiguration("autostart"),
                    "log_level": LaunchConfiguration("log_level"),
                    "slam": "False",
                    "use_composition": "False",
                    "use_respawn": "False",
                }.items(),
            ),
        ]
    )
