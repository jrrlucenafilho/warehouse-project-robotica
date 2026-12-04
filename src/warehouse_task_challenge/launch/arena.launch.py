import os
import tempfile
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    if isinstance(value, bool):
        return value
    normalized = str(value).strip().lower()
    if normalized in ('1', 'true', 'yes', 'on', 'sim'):
        return True
    if normalized in ('0', 'false', 'no', 'off', 'nao', 'não'):
        return False
    raise ValueError('Valor booleano invalido: %r' % value)


def _override(context, name, default, converter):
    raw = context.perform_substitution(LaunchConfiguration(name)).strip()
    return default if raw == '' else converter(raw)


def _resolve_config_path(config_dir, value, fallback):
    value = value or fallback
    if os.path.isabs(value):
        return value
    return os.path.join(config_dir, value)


def _prepare_and_launch(context, *args, **kwargs):
    aws_share = get_package_share_directory('aws_robomaker_small_warehouse_world')
    challenge_share = get_package_share_directory('warehouse_task_challenge')
    config_dir = os.path.join(challenge_share, 'config')

    requested_config = context.perform_substitution(
        LaunchConfiguration('config_file')).strip()
    config_path = requested_config or os.path.join(config_dir, 'challenge.yaml')
    if not os.path.isabs(config_path):
        config_path = os.path.abspath(config_path)
    if not os.path.isfile(config_path):
        raise RuntimeError('Arquivo de configuracao do desafio nao encontrado: ' + config_path)
    with open(config_path, 'r', encoding='utf-8') as stream:
        settings = yaml.safe_load(stream) or {}

    settings_dir = os.path.dirname(config_path)
    challenge = settings.get('challenge', {})
    visual = settings.get('visual', {})
    simulation = settings.get('simulation', {})
    mission = settings.get('mission', {})
    obstacles = settings.get('dynamic_obstacles', {})
    dynamic_event = settings.get('dynamic_event', {})

    # Values from config/challenge.yaml are the defaults. Non-empty launch
    # arguments override them, preserving convenient command-line tuning.
    robot_name = _override(context, 'robot_name', challenge.get('robot_name', 'student_robot'), str)
    arrival_tolerance = _override(context, 'arrival_tolerance', float(challenge.get('arrival_tolerance', 0.65)), float)
    max_time_sec = _override(context, 'max_time_sec', float(challenge.get('max_time_sec', 600.0)), float)
    dynamic_event_delay_sec = _override(context, 'dynamic_event_delay_sec', float(dynamic_event.get('delay_sec', challenge.get('dynamic_event_delay_sec', 45.0))), float)
    enable_dynamic_event = _override(context, 'enable_dynamic_event', bool(dynamic_event.get('enabled', True)), _as_bool)
    verbose = _override(context, 'verbose', bool(challenge.get('verbose', False)), _as_bool)
    color_logs = _override(context, 'color_logs', bool(challenge.get('color_logs', True)), _as_bool)
    verbose_state_period_sec = _override(context, 'verbose_state_period_sec', float(challenge.get('verbose_state_period_sec', 2.0)), float)
    visual_debug = _override(context, 'visual_debug', bool(challenge.get('visual_debug', True)), _as_bool)
    require_plan_submission = _override(context, 'require_plan_submission', bool(challenge.get('require_plan_submission', True)), _as_bool)
    enable_dynamic_obstacles = _override(context, 'enable_dynamic_obstacles', bool(obstacles.get('enabled', True)), _as_bool)
    show_station_signs = _override(context, 'show_station_signs', bool(visual.get('show_station_signs', True)), _as_bool)
    show_active_objective_circle = _override(context, 'show_active_objective_circle', bool(visual.get('show_active_objective_circle', True)), _as_bool)
    circle_radius = _override(context, 'circle_radius', float(visual.get('circle_radius', 0.88)), float)
    circle_height = _override(context, 'circle_height', float(visual.get('circle_height', 0.055)), float)
    circle_segments = _override(context, 'circle_segments', int(visual.get('circle_segments', 64)), int)
    circle_strip_width = _override(context, 'circle_strip_width', float(visual.get('circle_strip_width', 0.12)), float)
    circle_strip_height = _override(context, 'circle_strip_height', float(visual.get('circle_strip_height', 0.022)), float)
    headless = _override(context, 'headless', bool(simulation.get('headless', False)), _as_bool)
    start_rviz = _override(context, 'start_rviz', bool(simulation.get('start_rviz', False)), _as_bool)
    mapping_mode = bool(simulation.get('mapping_mode', False))
    randomize_mission = bool(mission.get('randomize', False))
    random_seed = int(mission.get('random_seed', -1))
    position_jitter_m = float(mission.get('position_jitter_m', 0.25))

    stations_file = _resolve_config_path(settings_dir, mission.get('stations_file'), 'stations.json')
    mission_file = _resolve_config_path(settings_dir, mission.get('mission_file'), 'mission.json')
    obstacle_file = _resolve_config_path(settings_dir, obstacles.get('config_file'), 'dynamic_obstacles.json')
    obstacle_service = str(obstacles.get('service_name', '/gazebo/set_entity_state'))

    source_world = _override(
        context, 'warehouse_world', simulation.get('warehouse_world', ''), str)
    if not source_world:
        source_world = os.path.join(aws_share, 'worlds', 'small_warehouse', 'small_warehouse.world')
    if not os.path.isfile(source_world):
        raise RuntimeError('Arquivo do mundo AWS nao encontrado: ' + source_world)

    # Keep the installed AWS world untouched. Add the state plugin and, when
    # enabled in the challenge config, the moving collision obstacles.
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
    spawn_dynamic_obstacles = enable_dynamic_obstacles and not mapping_mode
    if spawn_dynamic_obstacles:
        obstacle_sdf = os.path.join(config_dir, 'dynamic_obstacles.sdf')
        obstacle_tree = ET.parse(obstacle_sdf)
        for model in list(obstacle_tree.getroot().findall('model')):
            world.append(model)

    world_variant = 'mapping' if mapping_mode or not enable_dynamic_obstacles else 'dynamic'
    patched_world = os.path.join(tempfile.gettempdir(), 'challenge04_small_warehouse_%s.world' % world_variant)
    tree.write(patched_world, encoding='utf-8', xml_declaration=True)

    # Use gazebo_ros directly so the patched AWS world is passed to gzserver.
    # The upstream AWS wrapper declares `world`, but its gzserver include does
    # not forward that argument. factory:=true loads libgazebo_ros_factory.so,
    # required for /spawn_entity and /delete_entity visual models.
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    gzserver_launch = os.path.join(gazebo_ros_share, 'launch', 'gzserver.launch.py')
    if not os.path.isfile(gzserver_launch):
        raise RuntimeError('Launch gzserver do gazebo_ros nao encontrado: ' + gzserver_launch)
    world_action = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gzserver_launch),
        launch_arguments={'world': patched_world, 'factory': 'true', 'init': 'true'}.items(),
    )
    gzclient_action = None
    if not headless:
        gzclient_launch = os.path.join(gazebo_ros_share, 'launch', 'gzclient.launch.py')
        if not os.path.isfile(gzclient_launch):
            raise RuntimeError('Launch gzclient do gazebo_ros nao encontrado: ' + gzclient_launch)
        gzclient_action = IncludeLaunchDescription(PythonLaunchDescriptionSource(gzclient_launch))

    evaluator_params = {
        'robot_name': robot_name,
        'arrival_tolerance': arrival_tolerance,
        'max_time_sec': max_time_sec,
        'dynamic_event_delay_sec': dynamic_event_delay_sec,
        'dynamic_event_enabled': enable_dynamic_event,
        'stations_file': stations_file,
        'mission_file': mission_file,
        'randomize_mission': randomize_mission,
        'random_seed': random_seed,
        'position_jitter_m': position_jitter_m,
        'mapping_mode': mapping_mode,
        'verbose': verbose,
        'color_logs': color_logs,
        'verbose_state_period_sec': verbose_state_period_sec,
        'visual_debug': visual_debug,
        'require_plan_submission': require_plan_submission,
    }
    evaluator = Node(
        package='warehouse_task_challenge', executable='evaluator', output='screen',
        parameters=[evaluator_params],
    )
    marker_spawner = Node(
        package='warehouse_task_challenge', executable='marker_spawner', output='screen',
        parameters=[{
            'stations_file': stations_file,
            'visual_debug': visual_debug,
            'color_logs': color_logs,
            'show_station_signs': show_station_signs,
            'show_active_objective_circle': show_active_objective_circle,
            'circle_radius': circle_radius,
            'circle_height': circle_height,
            'circle_segments': circle_segments,
            'circle_strip_width': circle_strip_width,
            'circle_strip_height': circle_strip_height,
        }],
    )
    actions = [world_action]
    if gzclient_action is not None:
        actions.append(gzclient_action)
    actions.append(TimerAction(period=4.0, actions=[evaluator, marker_spawner]))

    if spawn_dynamic_obstacles:
        obstacle_manager = Node(
            package='warehouse_task_challenge', executable='dynamic_obstacle_manager', output='screen',
            parameters=[{
                'obstacles_file': obstacle_file,
                'service_name': obstacle_service,
                'color_logs': color_logs,
            }],
        )
        actions.append(TimerAction(period=6.0, actions=[obstacle_manager]))

    if start_rviz:
        actions.append(Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', os.path.join(challenge_share, 'rviz', 'warehouse_challenge.rviz')],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value='', description='Arquivo YAML com os parametros iniciais do desafio'),
        DeclareLaunchArgument('warehouse_world', default_value='', description='Caminho opcional do SDF do warehouse'),
        DeclareLaunchArgument('robot_name', default_value='', description='Sobrescreve challenge.robot_name do YAML'),
        DeclareLaunchArgument('headless', default_value='', description='Sobrescreve simulation.headless do YAML'),
        DeclareLaunchArgument('start_rviz', default_value='', description='Sobrescreve simulation.start_rviz do YAML'),
        DeclareLaunchArgument('arrival_tolerance', default_value='', description='Sobrescreve challenge.arrival_tolerance do YAML'),
        DeclareLaunchArgument('max_time_sec', default_value='', description='Sobrescreve challenge.max_time_sec do YAML'),
        DeclareLaunchArgument('dynamic_event_delay_sec', default_value='', description='Sobrescreve dynamic_event.delay_sec do YAML'),
        DeclareLaunchArgument('enable_dynamic_event', default_value='', description='Ativa/desativa o evento logistico automatico configurado no YAML'),
        DeclareLaunchArgument('verbose', default_value='', description='Sobrescreve challenge.verbose do YAML'),
        DeclareLaunchArgument('color_logs', default_value='', description='Habilita/desabilita cores e prefixos dos logs do pacote'),
        DeclareLaunchArgument('verbose_state_period_sec', default_value='', description='Sobrescreve challenge.verbose_state_period_sec do YAML'),
        DeclareLaunchArgument('visual_debug', default_value='', description='Sobrescreve challenge.visual_debug do YAML'),
        DeclareLaunchArgument('require_plan_submission', default_value='', description='Sobrescreve challenge.require_plan_submission do YAML'),
        DeclareLaunchArgument('enable_dynamic_obstacles', default_value='', description='Sobrescreve dynamic_obstacles.enabled do YAML'),
        DeclareLaunchArgument('show_station_signs', default_value='', description='Sobrescreve visual.show_station_signs do YAML'),
        DeclareLaunchArgument('show_active_objective_circle', default_value='', description='Sobrescreve visual.show_active_objective_circle do YAML'),
        DeclareLaunchArgument('circle_radius', default_value='', description='Sobrescreve visual.circle_radius do YAML'),
        DeclareLaunchArgument('circle_height', default_value='', description='Sobrescreve visual.circle_height do YAML'),
        DeclareLaunchArgument('circle_segments', default_value='', description='Sobrescreve visual.circle_segments do YAML'),
        DeclareLaunchArgument('circle_strip_width', default_value='', description='Sobrescreve visual.circle_strip_width do YAML'),
        DeclareLaunchArgument('circle_strip_height', default_value='', description='Sobrescreve visual.circle_strip_height do YAML'),
        OpaqueFunction(function=_prepare_and_launch),
    ])
