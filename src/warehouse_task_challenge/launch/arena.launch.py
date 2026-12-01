import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _prepare_and_launch(context, *args, **kwargs):
    aws_share = get_package_share_directory('aws_robomaker_small_warehouse_world')
    challenge_share = get_package_share_directory('warehouse_task_challenge')
    source_world = context.perform_substitution(LaunchConfiguration('warehouse_world'))
    if not source_world:
        source_world = os.path.join(aws_share, 'worlds', 'small_warehouse', 'small_warehouse.world')
    if not os.path.isfile(source_world):
        raise RuntimeError('Arquivo do mundo AWS nao encontrado: ' + source_world)

    # O mundo original nao inclui o plugin gazebo_ros_state. Geramos uma copia
    # temporaria sem modificar o pacote AWS, adicionando a publicacao de ModelStates.
    tree = ET.parse(source_world)
    world = tree.getroot().find('world')
    if world is None:
        raise RuntimeError('SDF sem elemento <world>: ' + source_world)
    has_state = any(p.attrib.get('filename') == 'libgazebo_ros_state.so' for p in world.findall('plugin'))
    if not has_state:
        plugin = ET.SubElement(world, 'plugin', {'name': 'challenge04_gazebo_state', 'filename': 'libgazebo_ros_state.so'})
        ros = ET.SubElement(plugin, 'ros')
        ET.SubElement(ros, 'namespace').text = '/gazebo'
        ET.SubElement(plugin, 'update_rate').text = '30.0'
    # Add collision-enabled obstacles to the copied world; the AWS source remains untouched.
    obstacle_sdf = os.path.join(challenge_share, 'config', 'dynamic_obstacles.sdf')
    obstacle_tree = ET.parse(obstacle_sdf)
    obstacle_root = obstacle_tree.getroot()
    for model in list(obstacle_root.findall('model')):
        world.append(model)

    patched_world = os.path.join(tempfile.gettempdir(), 'challenge04_small_warehouse_dynamic.world')
    tree.write(patched_world, encoding='utf-8', xml_declaration=True)

    warehouse_launch = os.path.join(aws_share, 'launch', 'small_warehouse.launch.py')
    if not os.path.isfile(warehouse_launch):
        raise RuntimeError('Launch AWS nao encontrado: ' + warehouse_launch)
    world_action = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(warehouse_launch),
        launch_arguments={
            'world': patched_world,
            'headless': LaunchConfiguration('headless'),
            'use_sim_time': 'False',
        }.items(),
    )
    config_dir = os.path.join(challenge_share, 'config')
    evaluator = Node(
        package='warehouse_task_challenge', executable='evaluator', output='screen',
        parameters=[{
            'robot_name': LaunchConfiguration('robot_name'),
            'arrival_tolerance': LaunchConfiguration('arrival_tolerance'),
            'max_time_sec': LaunchConfiguration('max_time_sec'),
            'dynamic_event_delay_sec': LaunchConfiguration('dynamic_event_delay_sec'),
            'stations_file': os.path.join(config_dir, 'stations.json'),
            'mission_file': os.path.join(config_dir, 'mission.json'),
        }],
    )
    marker_spawner = Node(
        package='warehouse_task_challenge', executable='marker_spawner', output='screen',
        parameters=[{'stations_file': os.path.join(config_dir, 'stations.json')}],
    )
    obstacle_manager = Node(
        package='warehouse_task_challenge', executable='dynamic_obstacle_manager', output='screen',
        parameters=[{
            'obstacles_file': os.path.join(config_dir, 'dynamic_obstacles.json'),
            'service_name': '/gazebo/set_entity_state',
        }],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(challenge_share, 'rviz', 'warehouse_challenge.rviz')],
        condition=IfCondition(LaunchConfiguration('start_rviz')),
    )
    # Delay curto para garantir que o gzserver e o servico /spawn_entity estejam ativos.
    return [world_action, TimerAction(period=4.0, actions=[evaluator, marker_spawner]),
            TimerAction(period=6.0, actions=[obstacle_manager]), rviz]


def generate_launch_description():
    aws_share = get_package_share_directory('aws_robomaker_small_warehouse_world')
    default_world = os.path.join(aws_share, 'worlds', 'small_warehouse', 'small_warehouse.world')
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='student_robot', description='Nome exato do modelo no Gazebo'),
        DeclareLaunchArgument('warehouse_world', default_value=default_world, description='Caminho do SDF do warehouse'),
        DeclareLaunchArgument('headless', default_value='False'),
        DeclareLaunchArgument('start_rviz', default_value='False'),
        DeclareLaunchArgument('arrival_tolerance', default_value='0.65'),
        DeclareLaunchArgument('max_time_sec', default_value='600.0'),
        DeclareLaunchArgument('dynamic_event_delay_sec', default_value='45.0'),
        OpaqueFunction(function=_prepare_and_launch),
    ])
