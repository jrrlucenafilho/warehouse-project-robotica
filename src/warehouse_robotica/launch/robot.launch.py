"""Spawn the differential-drive warehouse robot in an already running Gazebo."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("warehouse_robotica")
    xacro_file = PathJoinSubstitution([
        pkg_share, "urdf", PythonExpression([
            "'warehouse_box_robot.urdf.xacro' if '", LaunchConfiguration("robot_model"),
            "' == 'box' else 'warehouse_robot.urdf.xacro'",
        ]),
    ])

    robot_name = LaunchConfiguration("robot_name")
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    z = LaunchConfiguration("z")
    yaw = LaunchConfiguration("yaw")
    use_sim_time = LaunchConfiguration("use_sim_time")

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file]), value_type=str
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_model", default_value="circular", choices=["circular", "box"],
                description="Geometria do robo e perfil Nav2 correspondente",
            ),
            DeclareLaunchArgument("robot_name", default_value="student_robot"),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("z", default_value="0.02"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": robot_description,
                        "use_sim_time": use_sim_time,
                    }
                ],
            ),
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                name="spawn_warehouse_robot",
                output="screen",
                arguments=[
                    "-topic",
                    "robot_description",
                    "-entity",
                    robot_name,
                    "-x",
                    x,
                    "-y",
                    y,
                    "-z",
                    z,
                    "-Y",
                    yaw,
                    "-timeout",
                    "120.0",
                ],
            ),
        ]
    )
