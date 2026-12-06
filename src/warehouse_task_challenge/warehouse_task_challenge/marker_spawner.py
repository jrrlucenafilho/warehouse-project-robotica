#!/usr/bin/env python3
"""Station markers and a dynamic 3-D next-objective billboard in Gazebo."""
import json
import math
import os
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from ament_index_python.packages import get_package_share_directory

COLORS = {
    'home': (0.75, 0.75, 0.75, 0.95),
    'pickup': (0.10, 0.35, 0.95, 0.95),
    'delivery': (0.10, 0.75, 0.25, 0.95),
    'inspection': (0.95, 0.68, 0.05, 0.95),
    'blocked': (0.95, 0.05, 0.05, 0.98),
}
OBJECTIVE_COLORS = {
    'PICK': (0.10, 0.35, 0.98, 1.0),
    'DELIVER': (0.08, 0.78, 0.25, 1.0),
    'INSPECT': (1.0, 0.62, 0.05, 1.0),
    'REPLAN': (0.95, 0.08, 0.04, 1.0),
    'PLAN': (0.55, 0.25, 0.88, 1.0),
    'IDLE': (0.30, 0.55, 0.85, 1.0),
    'DONE': (0.15, 0.65, 0.35, 1.0),
}

# 5x7 bitmap glyphs rendered as small 3-D boxes on both faces of the sign.
FONT = {
 'A':('01110','10001','10001','11111','10001','10001','10001'),
 'B':('11110','10001','10001','11110','10001','10001','11110'),
 'C':('01111','10000','10000','10000','10000','10000','01111'),
 'D':('11110','10001','10001','10001','10001','10001','11110'),
 'E':('11111','10000','10000','11110','10000','10000','11111'),
 'F':('11111','10000','10000','11110','10000','10000','10000'),
 'G':('01111','10000','10000','10111','10001','10001','01111'),
 'H':('10001','10001','10001','11111','10001','10001','10001'),
 'I':('11111','00100','00100','00100','00100','00100','11111'),
 'J':('00111','00010','00010','00010','10010','10010','01100'),
 'K':('10001','10010','10100','11000','10100','10010','10001'),
 'L':('10000','10000','10000','10000','10000','10000','11111'),
 'M':('10001','11011','10101','10101','10001','10001','10001'),
 'N':('10001','11001','10101','10011','10001','10001','10001'),
 'O':('01110','10001','10001','10001','10001','10001','01110'),
 'P':('11110','10001','10001','11110','10000','10000','10000'),
 'Q':('01110','10001','10001','10001','10101','10010','01101'),
 'R':('11110','10001','10001','11110','10100','10010','10001'),
 'S':('01111','10000','10000','01110','00001','00001','11110'),
 'T':('11111','00100','00100','00100','00100','00100','00100'),
 'U':('10001','10001','10001','10001','10001','10001','01110'),
 'V':('10001','10001','10001','10001','10001','01010','00100'),
 'W':('10001','10001','10001','10101','10101','10101','01010'),
 'X':('10001','10001','01010','00100','01010','10001','10001'),
 'Y':('10001','10001','01010','00100','00100','00100','00100'),
 'Z':('11111','00001','00010','00100','01000','10000','11111'),
 '0':('01110','10001','10011','10101','11001','10001','01110'),
 '1':('00100','01100','00100','00100','00100','00100','01110'),
 '2':('01110','10001','00001','00010','00100','01000','11111'),
 '3':('11110','00001','00001','01110','00001','00001','11110'),
 '4':('00010','00110','01010','10010','11111','00010','00010'),
 '5':('11111','10000','10000','11110','00001','00001','11110'),
 '6':('01110','10000','10000','11110','10001','10001','01110'),
 '7':('11111','00001','00010','00100','01000','01000','01000'),
 '8':('01110','10001','10001','01110','10001','10001','01110'),
 '9':('01110','10001','10001','01111','00001','00001','01110'),
 ':':('00000','00100','00100','00000','00100','00100','00000'),
 '-':('00000','00000','00000','11111','00000','00000','00000'),
 ' ':('00000','00000','00000','00000','00000','00000','00000'),
}


class MarkerSpawner(Node):
    def __init__(self):
        super().__init__('challenge04_marker_spawner')
        self.declare_parameter('stations_file', '')
        self.declare_parameter('visual_debug', True)
        self.declare_parameter('color_logs', True)
        self.declare_parameter('show_station_signs', True)
        self.declare_parameter('show_active_objective_circle', True)
        self.declare_parameter('circle_radius', 0.88)
        self.declare_parameter('circle_height', 0.055)
        self.declare_parameter('circle_segments', 64)
        self.declare_parameter('circle_strip_width', 0.12)
        self.declare_parameter('circle_strip_height', 0.022)
        path = self.get_parameter('stations_file').value
        if not path:
            share = get_package_share_directory('warehouse_task_challenge')
            path = os.path.join(share, 'config', 'stations.json')
        with open(path, 'r', encoding='utf-8') as f:
            self.stations = json.load(f)
        self.visual_debug = bool(self.get_parameter('visual_debug').value)
        self.color_logs = bool(self.get_parameter('color_logs').value)
        self.show_station_signs = bool(self.get_parameter('show_station_signs').value)
        self.show_active_objective_circle = bool(self.get_parameter('show_active_objective_circle').value)
        self.circle_radius = max(0.25, float(self.get_parameter('circle_radius').value))
        self.circle_height = float(self.get_parameter('circle_height').value)
        self.circle_segments = max(16, min(256, int(self.get_parameter('circle_segments').value)))
        self.circle_strip_width = max(0.025, float(self.get_parameter('circle_strip_width').value))
        self.circle_strip_height = max(0.005, float(self.get_parameter('circle_strip_height').value))
        self.blocked = set()
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete_client = self.create_client(DeleteEntity, '/delete_entity')
        self.marker_pub = self.create_publisher(MarkerArray, '/challenge04/visual_markers', 10)
        self.tf_static = StaticTransformBroadcaster(self)
        self.objective_payload = None
        self.mission_received = False
        self.objective_signature = None
        self.objective_generation = 0
        self.active_objective_model = None
        self.active_objective_sign = None
        self.active_objective_ring_generation = -1
        self.active_objective_sign_generation = -1
        self.objective_spawn_inflight = set()
        self.spawned_station_markers = set()
        self.pending_station_markers = set()
        self.pending_deletes = set()
        self.delete_inflight = set()
        self.delete_waiting_absence = set()
        self.delete_retry_after = {}
        self.objective_retry_after = {}
        self.gazebo_model_names = set()
        self.last_model_states_rx = None
        self.spawn_accept_times = {}
        self.spawn_expected_poses = {}
        self.spawn_verification_reported = set()
        self.last_spawn_service_warning = 0.0
        self.session_id = uuid.uuid4().hex[:8]

        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'world'
        tf.child_frame_id = 'challenge04_world'
        tf.transform.rotation.w = 1.0
        self.tf_static.sendTransform(tf)
        self.create_subscription(String, '/challenge04/events', self.event_cb, 50)
        mission_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/challenge04/mission', self.mission_cb, mission_qos)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.model_states_cb, 10)
        if self.visual_debug:
            latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, '/challenge04/visual_objective', self.objective_cb, latched)
        self.timer = self.create_timer(1.0, self.publish_rviz_markers)
        # Non-blocking retry: keep desired visuals pending until Gazebo Factory is ready.
        self.spawn_retry_timer = self.create_timer(0.5, self.retry_visual_spawns)
        self.log_info(
            'Debug visual: %s | placas de estacao: %s | circulo somente no objetivo ativo: %s' %
            ('ATIVADO' if self.visual_debug else 'desativado',
             'ATIVADAS' if self.show_station_signs else 'desativadas',
             'ATIVADO' if self.show_active_objective_circle else 'desativado'))

    def _tagged_message(self, message):
        # Keep formatting separate from logging: each severity must have its
        # own rclpy call site to avoid Humble CallerId severity collisions.
        prefix = '\033[95m[DEBUG VISUAL]\033[0m ' if self.color_logs else '[DEBUG VISUAL] '
        return prefix + str(message)

    def log_info(self, message):
        self.get_logger().info(self._tagged_message(message))

    def log_warning(self, message):
        self.get_logger().warning(self._tagged_message(message))

    def log_error(self, message):
        self.get_logger().error(self._tagged_message(message))

    def log_debug(self, message):
        self.get_logger().debug(self._tagged_message(message))

    @staticmethod
    def rgba(kind):
        return COLORS.get(kind, COLORS['home'])

    @staticmethod
    def sdf_marker(name, kind, blocked=False):
        color = COLORS['blocked'] if blocked else COLORS.get(kind, COLORS['home'])
        r, g, b, a = color
        board_color = (0.95, 0.08, 0.05, 1.0) if blocked else (r, g, b, 1.0)
        br, bg, bb, ba = board_color
        return f'''<?xml version="1.0"?>
<sdf version="1.6"><model name="{name}"><static>true</static><link name="link">
 <visual name="post"><pose>0 0 0.42 0 0 0</pose><geometry><cylinder><radius>0.035</radius><length>0.80</length></cylinder></geometry><material><ambient>0.12 0.12 0.12 1</ambient><diffuse>0.12 0.12 0.12 1</diffuse></material></visual>
 <visual name="sign"><pose>0 0 0.78 0 0 0</pose><geometry><box><size>0.72 0.10 0.38</size></box></geometry><material><ambient>{br} {bg} {bb} {ba}</ambient><diffuse>{br} {bg} {bb} {ba}</diffuse></material></visual>
</link></model></sdf>'''

    def spawn_entity(self, name, x, y, kind, blocked=False):
        """Request a station/block marker spawn without blocking the executor."""
        if (name in self.spawned_station_markers or name in self.pending_station_markers
                or name in self.pending_deletes or name in self.delete_inflight
                or name in self.delete_waiting_absence):
            return
        if not self.spawn_client.service_is_ready():
            return
        req = SpawnEntity.Request()
        req.name = name
        req.xml = self.sdf_marker(name, kind, blocked)
        req.robot_namespace = ''
        req.reference_frame = 'world'
        req.initial_pose.position.x = float(x)
        req.initial_pose.position.y = float(y)
        req.initial_pose.position.z = 0.0
        req.initial_pose.orientation.w = 1.0
        self.pending_station_markers.add(name)
        future = self.spawn_client.call_async(req)
        future.add_done_callback(lambda f, entity=name: self._spawn_done(f, entity))

    def _spawn_done(self, future, name):
        self.pending_station_markers.discard(name)
        try:
            result = future.result()
            if not result.success:
                self.log_warning('Spawn do marcador %s recusado pelo Gazebo: %s' %
                                          (name, result.status_message))
            else:
                self.spawned_station_markers.add(name)
                self.spawn_accept_times[name] = self.get_clock().now().nanoseconds / 1e9
                station_name = name.replace('challenge04_marker_', '')
                station_data = self.stations.get(station_name, {})
                self.spawn_expected_poses[name] = (float(station_data.get('x', 0.0)), float(station_data.get('y', 0.0)), 0.0)
                self.log_info('Spawn aceito pelo Gazebo para marcador de estacao: %s' % name)
        except Exception as exc:
            self.log_error('Falha no spawn do marcador %s: %s' % (name, exc))

    def model_states_cb(self, msg):
        self.gazebo_model_names = set(msg.name)
        # Do not reuse an entity name until Gazebo confirms the deleted model
        # has disappeared from ModelStates. This closes the delete/spawn race.
        for deleted_name in list(self.delete_waiting_absence):
            if deleted_name not in self.gazebo_model_names:
                self._finalize_deleted_entity(deleted_name)
        model_poses = {name: msg.pose[idx].position for idx, name in enumerate(msg.name) if idx < len(msg.pose)}
        self.last_model_states_rx = self.get_clock().now().nanoseconds / 1e9
        now = self.get_clock().now().nanoseconds / 1e9
        for name in list(self.spawn_accept_times):
            if name in self.gazebo_model_names:
                if name not in self.spawn_verification_reported:
                    self.spawn_verification_reported.add(name)
                    if name.startswith('challenge04_objective_ring_'):
                        position = model_poses.get(name)
                        expected = self.spawn_expected_poses.get(name)
                        if position is not None and expected is not None:
                            error = math.hypot(float(position.x) - expected[0], float(position.y) - expected[1])
                            self.log_info(
                                'CIRCULO CONFIRMADO em /gazebo/model_states: %s | posicao Gazebo=(%.3f, %.3f, %.3f) | alvo=(%.3f, %.3f) | erro_xy=%.3f m.' %
                                (name, position.x, position.y, position.z, expected[0], expected[1], error))
                            if error > 0.20:
                                self.log_error('CIRCULO existe no Gazebo, mas foi criado fora da estacao esperada (erro %.3f m).' % error)
                        else:
                            self.log_info('CIRCULO CONFIRMADO em /gazebo/model_states: %s' % name)
                    elif name.startswith('challenge04_objective_sign_'):
                        position = model_poses.get(name)
                        if position is not None:
                            self.log_info('PAINEL CONFIRMADO em /gazebo/model_states: %s | pos=(%.3f, %.3f, %.3f).' % (name, position.x, position.y, position.z))
                        else:
                            self.log_info('PAINEL DO OBJETIVO CONFIRMADO em /gazebo/model_states: %s' % name)
                    else:
                        self.log_debug('Modelo visual confirmado em /gazebo/model_states: %s' % name)
            elif now - self.spawn_accept_times[name] > 4.0 and name not in self.spawn_verification_reported:
                self.spawn_verification_reported.add(name)
                self.log_error(
                    'Gazebo respondeu spawn=true, mas %s ainda NAO aparece em /gazebo/model_states. '
                    'A entidade sera removida e o spawn tentado novamente.' % name)
                if name == self.active_objective_model:
                    self.active_objective_model = None
                    self.active_objective_ring_generation = -1
                    self.objective_retry_after[(self.objective_generation, 'ring')] = now + 1.5
                    self.delete_entity(name)
                elif name == self.active_objective_sign:
                    self.active_objective_sign = None
                    self.active_objective_sign_generation = -1
                    self.objective_retry_after[(self.objective_generation, 'sign')] = now + 1.5
                    self.delete_entity(name)

    def mission_cb(self, msg):
        try:
            payload = json.loads(msg.data)
            stations = payload.get('stations')
            if not isinstance(stations, dict) or not stations:
                return
            changed = False
            for name, position in stations.items():
                old = self.stations.get(name)
                if old is None or abs(float(old.get('x', 0.0)) - float(position['x'])) > 1e-6 or abs(float(old.get('y', 0.0)) - float(position['y'])) > 1e-6:
                    changed = True
                    break
            self.stations = stations
            self.mission_received = True
            if changed:
                # Remove old static station signs; the retry timer will respawn
                # them at the coordinates published by the evaluator.
                for name in list(self.spawned_station_markers):
                    if name.startswith('challenge04_marker_'):
                        self.delete_entity(name)
                self.log_info('Coordenadas das estacoes atualizadas a partir de /challenge04/mission (%s).' %
                              payload.get('scenario', {}).get('mode', 'STATIC'))
        except Exception as exc:
            self.log_warning('Falha ao ler estacoes de /challenge04/mission: %s' % exc)

    def retry_visual_spawns(self):
        if not self.visual_debug:
            return
        # Deletions are processed independently of spawn readiness.
        self.process_pending_deletes()
        if not self.spawn_client.service_is_ready():
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self.last_spawn_service_warning > 5.0:
                self.last_spawn_service_warning = now
                self.log_warning(
                    'Aguardando /spawn_entity (gazebo_ros_factory). Marcadores visuais serao tentados novamente.')
            return

        if self.show_station_signs and self.mission_received:
            for station, data in self.stations.items():
                self.spawn_entity('challenge04_marker_' + station,
                                  data['x'], data['y'], data['kind'])

        payload = self.objective_payload or {}
        if not payload.get('visible', False):
            return
        generation = self.objective_generation
        if self.show_active_objective_circle and self.active_objective_ring_generation != generation:
            self.spawn_objective_entity(generation, payload, 'ring')
        if self.active_objective_sign_generation != generation:
            self.spawn_objective_entity(generation, payload, 'sign')

    def spawn_initial_markers(self):
        # Compatibility helper; the timer handles retries when Gazebo becomes ready.
        self.retry_visual_spawns()

    def delete_entity(self, name):
        # Queue an idempotent delete; never assume async deletion is immediate.
        if not name:
            return
        if name in self.delete_waiting_absence or name in self.delete_inflight:
            return
        self.pending_deletes.add(name)

    def process_pending_deletes(self):
        if not self.pending_deletes or not self.delete_client.service_is_ready():
            return
        now = self.get_clock().now().nanoseconds / 1e9
        for name in list(self.pending_deletes):
            if name in self.delete_inflight or now < self.delete_retry_after.get(name, 0.0):
                continue
            req = DeleteEntity.Request()
            req.name = name
            self.delete_inflight.add(name)
            future = self.delete_client.call_async(req)
            future.add_done_callback(lambda f, entity=name: self._delete_done(f, entity))

    def _delete_done(self, future, name):
        self.delete_inflight.discard(name)
        try:
            response = future.result()
            status = str(getattr(response, 'status_message', '') or '')
            status_l = status.lower()
            if response.success or name not in self.gazebo_model_names or any(
                    phrase in status_l for phrase in ('does not exist', 'not found', 'unknown entity')):
                self.pending_deletes.discard(name)
                self.delete_waiting_absence.add(name)
                self.log_debug('Delete processado para %s; aguardando confirmacao de ausencia em ModelStates.' % name)
                if name not in self.gazebo_model_names:
                    self._finalize_deleted_entity(name)
            else:
                self.delete_retry_after[name] = self.get_clock().now().nanoseconds / 1e9 + 0.75
                self.log_warning('Delete de %s nao confirmado: %s; nova tentativa sera feita.' % (name, status))
        except Exception as exc:
            self.delete_retry_after[name] = self.get_clock().now().nanoseconds / 1e9 + 0.75
            self.log_warning('Excecao ao remover %s: %s; nova tentativa sera feita.' % (name, exc))

    def _finalize_deleted_entity(self, name):
        self.pending_deletes.discard(name)
        self.delete_inflight.discard(name)
        self.delete_waiting_absence.discard(name)
        self.delete_retry_after.pop(name, None)
        self.spawned_station_markers.discard(name)
        self.pending_station_markers.discard(name)
        self.spawn_accept_times.pop(name, None)
        self.spawn_expected_poses.pop(name, None)
        self.spawn_verification_reported.discard(name)
        if self.active_objective_model == name:
            self.active_objective_model = None
            self.active_objective_ring_generation = -1
        if self.active_objective_sign == name:
            self.active_objective_sign = None
            self.active_objective_sign_generation = -1

    @staticmethod
    def _safe_lines(payload):
        lines = payload.get('lines', [])[:3]
        cleaned = []
        for line in lines:
            value = str(line).upper().replace('_', '-')
            value = ''.join(ch if ch in FONT else ' ' for ch in value)
            cleaned.append(value[:14])
        while len(cleaned) < 3:
            cleaned.append(' ')
        return cleaned

    @staticmethod
    def _pixel_visual(name, x, y, z, px, color):
        r, g, b, a = color
        return (f'<visual name="{name}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>'
                f'<geometry><box><size>0.028 {px:.4f} {px:.4f}</size></box></geometry>'
                f'<material><ambient>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</ambient>'
                f'<diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</diffuse></material></visual>')

    def objective_sdf(self, model_name, payload):
        """Build a collision-free Gazebo billboard with readable 5x7 text."""
        lines = self._safe_lines(payload)
        color = OBJECTIVE_COLORS.get(payload.get('mode', 'IDLE'), OBJECTIVE_COLORS['IDLE'])
        max_chars = max(1, max(len(line) for line in lines))
        px = 0.040
        advance = 6.0 * px
        width = max(2.9, max_chars * advance + 0.42)
        board_height = 1.42
        board_center_z = 2.18
        visuals = []
        r, g, b, _ = color
        # Floor ring is generated as a separate Gazebo model.
        visuals.append(f'''<visual name="pointer_shaft"><pose>0 0 0.92 0 0 0</pose>
 <geometry><cylinder><radius>0.055</radius><length>1.55</length></cylinder></geometry>
 <material><ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse></material></visual>''')
        visuals.append(f'''<visual name="pointer_head"><pose>0 0 0.23 3.141593 0 0</pose>
 <geometry><cone><radius>0.30</radius><length>0.48</length></cone></geometry>
 <material><ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse></material></visual>''')
        visuals.append(f'''<visual name="sign_backing"><pose>0 0 {board_center_z:.3f} 0 0 0</pose>
 <geometry><box><size>0.085 {width:.3f} {board_height:.3f}</size></box></geometry>
 <material><ambient>0.055 0.065 0.085 1</ambient><diffuse>0.055 0.065 0.085 1</diffuse></material></visual>''')
        text_color = (1.0, 1.0, 1.0, 1.0)
        row_pitch = 0.425
        for row, line in enumerate(lines):
            line_width = len(line) * advance - px
            x_start = -line_width / 2.0
            z_center = board_center_z + row_pitch - row * row_pitch
            for ci, char in enumerate(line):
                glyph = FONT.get(char, FONT[' '])
                for gy, glyph_row in enumerate(glyph):
                    for gx, bit in enumerate(glyph_row):
                        if bit != '1':
                            continue
                        x = x_start + ci * advance + gx * px
                        z = z_center + (3 - gy) * px
                        visuals.append(self._pixel_visual(f'p{row}_{ci}_{gy}_{gx}_front', -0.058, x, z, px * 0.92, text_color))
                        visuals.append(self._pixel_visual(f'p{row}_{ci}_{gy}_{gx}_back', 0.058, x, z, px * 0.92, text_color))
        x, y = float(payload.get('x', 0.0)), float(payload.get('y', 0.0))
        return (f'''<?xml version="1.0"?>
<sdf version="1.6"><model name="{model_name}"><static>true</static>
 <link name="objective_visual">{''.join(visuals)}</link>
</model></sdf>''')

    def objective_ring_sdf(self, model_name, payload):
        'Build a bright, floor-level colored objective disk/ring without collisions.'
        color = OBJECTIVE_COLORS.get(payload.get('mode', 'IDLE'), OBJECTIVE_COLORS['IDLE'])
        r, g, b, _ = color
        visuals = []

        # A translucent filled disk makes the target visible from the Gazebo GUI
        # even when the camera is oblique or the ring segments are partly occluded.
        disk_radius = self.circle_radius * 0.78
        disk_z = max(0.038, self.circle_height - 0.010)
        visuals.append(f'''<visual name="objective_floor_disk">
 <cast_shadows>false</cast_shadows>
 <pose>0 0 {disk_z:.5f} 0 0 0</pose>
 <geometry><cylinder><radius>{disk_radius:.4f}</radius><length>0.012</length></cylinder></geometry>
 <material><ambient>{r:.3f} {g:.3f} {b:.3f} 0.62</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} 0.62</diffuse><emissive>{r * 0.35:.3f} {g * 0.35:.3f} {b * 0.35:.3f} 1</emissive></material>
 <transparency>0.38</transparency>
</visual>''')

        # Bold perimeter: overlapping rectangular strips form a continuous circle.
        strip_length = (2.0 * math.pi * self.circle_radius / self.circle_segments) * 1.55
        ring_z = self.circle_height
        for segment in range(self.circle_segments):
            angle = 2.0 * math.pi * segment / self.circle_segments
            ring_x = self.circle_radius * math.cos(angle)
            ring_y = self.circle_radius * math.sin(angle)
            yaw = angle + math.pi / 2.0
            visuals.append(f'''<visual name="floor_ring_{segment:03d}">
 <cast_shadows>false</cast_shadows>
 <pose>{ring_x:.5f} {ring_y:.5f} {ring_z:.5f} 0 0 {yaw:.6f}</pose>
 <geometry><box><size>{strip_length:.4f} {self.circle_strip_width:.4f} {self.circle_strip_height:.4f}</size></box></geometry>
 <material><ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse><emissive>{r:.3f} {g:.3f} {b:.3f} 1</emissive></material>
</visual>''')
        return (f'''<?xml version="1.0"?>
<sdf version="1.6"><model name="{model_name}"><static>true</static>
 <link name="objective_ring_link">{''.join(visuals)}</link>
</model></sdf>''')

    def _register_objective_entity(self, generation, name, kind, payload, reused=False):
        if generation != self.objective_generation:
            self.delete_entity(name)
            return
        now = self.get_clock().now().nanoseconds / 1e9
        self.spawn_accept_times[name] = now
        self.spawn_expected_poses[name] = (
            float(payload.get('x', 0.0)), float(payload.get('y', 0.0)), 0.0)
        self.spawn_verification_reported.discard(name)
        self.objective_retry_after.pop((generation, kind), None)
        if kind == 'ring':
            self.active_objective_model = name
            self.active_objective_ring_generation = generation
        else:
            self.active_objective_sign = name
            self.active_objective_sign_generation = generation
        label = 'ENTIDADE EXISTENTE REUTILIZADA' if reused else 'Spawn ACEITO'
        self.log_info(
            '%s no Gazebo: %s | tipo=%s | tarefa=%s | estacao=%s | pos=(%.2f, %.2f). '
            'Aguardando/confirmando /gazebo/model_states.' %
            (label, name, kind.upper(), payload.get('task_id'), payload.get('station'),
             float(payload.get('x', 0.0)), float(payload.get('y', 0.0))))
        if name in self.gazebo_model_names:
            # Leave verification unreported so model_states_cb emits the
            # same pose-confirmation log used for a normal successful spawn.
            self.log_debug('Modelo %s ja consta em /gazebo/model_states.' % name)

    def spawn_objective_entity(self, generation, payload, kind):
        key = (generation, kind)
        if key in self.objective_spawn_inflight:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if now < self.objective_retry_after.get(key, 0.0):
            return
        if not self.spawn_client.service_is_ready():
            return
        if kind == 'ring' and not self.show_active_objective_circle:
            return
        prefix = 'challenge04_objective_ring_' if kind == 'ring' else 'challenge04_objective_sign_'
        name = '%s%s_%04d' % (prefix, self.session_id, generation)
        if (name in self.pending_deletes or name in self.delete_inflight
                or name in self.delete_waiting_absence):
            return
        # Reconcile first: an earlier request may have created the model even
        # though its response was lost or reported a duplicate entity.
        if name in self.gazebo_model_names:
            self._register_objective_entity(generation, name, kind, payload, reused=True)
            return
        req = SpawnEntity.Request()
        req.name = name
        req.xml = self.objective_ring_sdf(name, payload) if kind == 'ring' else self.objective_sdf(name, payload)
        req.robot_namespace = ''
        req.reference_frame = 'world'
        req.initial_pose.position.x = float(payload.get('x', 0.0))
        req.initial_pose.position.y = float(payload.get('y', 0.0))
        req.initial_pose.position.z = 0.0
        req.initial_pose.orientation.w = 1.0
        self.objective_spawn_inflight.add(key)
        future = self.spawn_client.call_async(req)
        spawn_payload = dict(payload)
        future.add_done_callback(
            lambda f, token=generation, entity=name, visual_kind=kind, data=spawn_payload:
                self._objective_spawn_done(f, token, entity, visual_kind, data))

    def _objective_spawn_done(self, future, generation, name, kind, payload):
        key = (generation, kind)
        self.objective_spawn_inflight.discard(key)
        try:
            response = future.result()
            if response.success:
                self._register_objective_entity(generation, name, kind, payload, reused=False)
                return
            status = str(getattr(response, 'status_message', '') or '')
            if 'already exists' in status.lower():
                if generation != self.objective_generation:
                    self.delete_entity(name)
                    return
                # Gazebo has the named entity already. Treat it as a successful
                # idempotent spawn instead of retrying the same request forever.
                self._register_objective_entity(generation, name, kind, payload, reused=True)
                self.log_warning(
                    'Gazebo informou que %s ja existe; a entidade foi reutilizada e nao sera criada novamente.' % name)
                return
            self.objective_retry_after[key] = self.get_clock().now().nanoseconds / 1e9 + 1.0
            self.log_error(
                'Spawn do %s %s recusado pelo Gazebo: %s; nova tentativa em 1 s.' %
                (kind, name, status))
        except Exception as exc:
            self.objective_retry_after[key] = self.get_clock().now().nanoseconds / 1e9 + 1.0
            self.log_error('Excecao no spawn do %s %s: %s; nova tentativa em 1 s.' %
                                    (kind, name, exc))

    def objective_cb(self, msg):
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.log_warning('Objetivo visual JSON invalido: %s' % exc)
            return
        signature = json.dumps({k: payload.get(k) for k in
            ('visible', 'mode', 'status', 'task_id', 'task_type', 'item', 'station',
             'x', 'y', 'lines', 'mission_version')}, sort_keys=True)
        if signature == self.objective_signature:
            # Keep the payload current; the retry timer will create a missing entity.
            self.objective_payload = payload
            return
        self.objective_signature = signature
        self.objective_payload = payload
        self.objective_generation += 1
        # Old requests remain in-flight until their service futures complete.
        old_ring, old_sign = self.active_objective_model, self.active_objective_sign
        self.active_objective_model = None
        self.active_objective_sign = None
        self.active_objective_ring_generation = -1
        self.active_objective_sign_generation = -1
        if old_ring:
            self.delete_entity(old_ring)
        if old_sign:
            self.delete_entity(old_sign)
        if payload.get('visible', False):
            self.log_info('Novo objetivo visual: tarefa=%s tipo=%s estacao=%s (%.2f, %.2f).' %
                (payload.get('task_id'), payload.get('mode'), payload.get('station'),
                 float(payload.get('x', 0.0)), float(payload.get('y', 0.0))))
        else:
            self.log_info('Objetivo visual oculto: status=%s.' % payload.get('status'))

    def event_cb(self, msg):
        try:
            event = json.loads(msg.data)
        except Exception:
            return
        if event.get('event') == 'DYNAMIC_CHANGE':
            station = event.get('blocked_station', 'PACK_A')
            self.blocked.add(station)
            if self.visual_debug and self.show_station_signs and station in self.stations:
                data = self.stations[station]
                self.spawn_entity('challenge04_blocked_' + station, data['x'], data['y'], 'blocked', True)
        elif event.get('event') == 'RESET':
            for station in list(self.blocked):
                self.delete_entity('challenge04_blocked_' + station)
            self.blocked.clear()

    def publish_rviz_markers(self):
        array = MarkerArray()
        now = self.get_clock().now().to_msg()
        if not self.visual_debug:
            self.marker_pub.publish(array)
            return
        if self.show_station_signs:
            station_items = enumerate(self.stations.items())
        else:
            station_items = []
        for idx, (station, data) in station_items:
            blocked = station in self.blocked
            color = self.rgba('blocked' if blocked else data['kind'])
            label = Marker()
            label.header.frame_id = 'world'; label.header.stamp = now
            label.ns = 'challenge04_station_labels'; label.id = 100 + idx
            label.type = Marker.TEXT_VIEW_FACING; label.action = Marker.ADD
            label.pose.position.x = float(data['x']); label.pose.position.y = float(data['y']); label.pose.position.z = 1.35
            label.pose.orientation.w = 1.0
            label.scale.z = 0.34
            label.color.r, label.color.g, label.color.b, label.color.a = color
            label.text = station + ('\nBLOQUEADA' if blocked else '')
            array.markers.append(label)
        if self.objective_payload and self.objective_payload.get('visible', False):
            obj = self.objective_payload
            c = OBJECTIVE_COLORS.get(obj.get('mode', 'IDLE'), OBJECTIVE_COLORS['IDLE'])
            if self.show_active_objective_circle:
                halo = Marker()
                halo.header.frame_id = 'world'; halo.header.stamp = now
                halo.ns = 'challenge04_active_objective'; halo.id = 1000
                halo.type = Marker.CYLINDER; halo.action = Marker.ADD
                halo.pose.position.x = float(obj.get('x', 0.0)); halo.pose.position.y = float(obj.get('y', 0.0)); halo.pose.position.z = self.circle_height + 0.009
                halo.pose.orientation.w = 1.0
                halo.scale.x = 2.0 * self.circle_radius; halo.scale.y = 2.0 * self.circle_radius; halo.scale.z = self.circle_strip_height
                halo.color.r, halo.color.g, halo.color.b, halo.color.a = (c[0], c[1], c[2], 0.32)
                array.markers.append(halo)
            else:
                marker = Marker(); marker.header.frame_id = 'world'; marker.header.stamp = now
                marker.ns = 'challenge04_active_objective'; marker.id = 1000; marker.action = Marker.DELETE
                array.markers.append(marker)
            text = Marker()
            text.header.frame_id = 'world'; text.header.stamp = now
            text.ns = 'challenge04_active_objective'; text.id = 1001
            text.type = Marker.TEXT_VIEW_FACING; text.action = Marker.ADD
            text.pose.position.x = float(obj.get('x', 0.0)); text.pose.position.y = float(obj.get('y', 0.0)); text.pose.position.z = 3.05
            text.pose.orientation.w = 1.0; text.scale.z = 0.42
            text.color.r, text.color.g, text.color.b, text.color.a = (c[0], c[1], c[2], 1.0)
            text.text = '\n'.join(obj.get('lines', []))
            array.markers.append(text)
        else:
            for mid in (1000, 1001):
                marker = Marker(); marker.header.frame_id = 'world'; marker.header.stamp = now
                marker.ns = 'challenge04_active_objective'; marker.id = mid; marker.action = Marker.DELETE
                array.markers.append(marker)
        self.marker_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = MarkerSpawner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
