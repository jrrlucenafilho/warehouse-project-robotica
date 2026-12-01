#!/usr/bin/env python3
"""Cria marcadores fisicos no Gazebo e rótulos MarkerArray para RViz2."""
import json
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from gazebo_msgs.srv import SpawnEntity, DeleteModel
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

class MarkerSpawner(Node):
    def __init__(self):
        super().__init__('challenge04_marker_spawner')
        self.declare_parameter('stations_file', '')
        path = self.get_parameter('stations_file').value
        if not path:
            share = get_package_share_directory('warehouse_task_challenge')
            path = os.path.join(share, 'config', 'stations.json')
        with open(path, 'r', encoding='utf-8') as f:
            self.stations = json.load(f)
        self.blocked = set()
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete_client = self.create_client(DeleteModel, '/delete_model')
        self.marker_pub = self.create_publisher(MarkerArray, '/challenge04/visual_markers', 10)
        self.tf_static = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'world'
        tf.child_frame_id = 'challenge04_world'
        tf.transform.rotation.w = 1.0
        self.tf_static.sendTransform(tf)
        self.create_subscription(String, '/challenge04/events', self.event_cb, 50)
        self.timer = self.create_timer(1.0, self.publish_rviz_markers)
        self.spawn_initial_markers()

    @staticmethod
    def rgba(kind):
        return COLORS.get(kind, COLORS['home'])

    @staticmethod
    def sdf_marker(name, kind, blocked=False):
        color = COLORS['blocked'] if blocked else COLORS.get(kind, COLORS['home'])
        r, g, b, a = color
        # Marcador sem colisao: disco no piso + poste + placa colorida.
        # A navegacao nao deve tratar o sinalizador visual como obstaculo.
        board_color = (0.95, 0.08, 0.05, 1.0) if blocked else (r, g, b, 1.0)
        br, bg, bb, ba = board_color
        return f"""<?xml version="1.0"?>
<sdf version="1.6"><model name="{name}"><static>true</static><link name="link">
 <visual name="floor_disc"><pose>0 0 0.018 0 0 0</pose><geometry><cylinder><radius>0.34</radius><length>0.025</length></cylinder></geometry><material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse></material></visual>
 <visual name="post"><pose>0 0 0.42 0 0 0</pose><geometry><cylinder><radius>0.035</radius><length>0.80</length></cylinder></geometry><material><ambient>0.12 0.12 0.12 1</ambient><diffuse>0.12 0.12 0.12 1</diffuse></material></visual>
 <visual name="sign"><pose>0 0 0.78 0 0 0</pose><geometry><box><size>0.72 0.10 0.38</size></box></geometry><material><ambient>{br} {bg} {bb} {ba}</ambient><diffuse>{br} {bg} {bb} {ba}</diffuse></material></visual>
</link></model></sdf>"""

    def spawn_entity(self, name, x, y, kind, blocked=False):
        if not self.spawn_client.service_is_ready():
            self.get_logger().warning('Servico /spawn_entity ainda indisponivel; nao foi possivel criar %s' % name)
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
        future = self.spawn_client.call_async(req)
        future.add_done_callback(lambda f, entity=name: self._spawn_done(f, entity))

    def _spawn_done(self, future, name):
        try:
            result = future.result()
            if not result.success:
                self.get_logger().warning('Spawn %s: %s' % (name, result.status_message))
            else:
                self.get_logger().info('Marcador Gazebo criado: %s' % name)
        except Exception as exc:
            self.get_logger().error('Falha ao criar %s: %s' % (name, exc))

    def spawn_initial_markers(self):
        self.get_logger().info('Aguardando /spawn_entity para inserir sinalizacao no warehouse...')
        if not self.spawn_client.wait_for_service(timeout_sec=35.0):
            self.get_logger().error('Servico /spawn_entity nao apareceu. Verifique gazebo_ros_factory.so.')
            return
        for station, data in self.stations.items():
            self.spawn_entity('challenge04_marker_' + station, data['x'], data['y'], data['kind'])

    def delete_entity(self, name):
        if not self.delete_client.service_is_ready():
            return
        req = DeleteModel.Request(); req.model_name = name
        self.delete_client.call_async(req)

    def event_cb(self, msg):
        try:
            event = json.loads(msg.data)
        except Exception:
            return
        if event.get('event') == 'DYNAMIC_CHANGE':
            station = event.get('blocked_station', 'PACK_A')
            self.blocked.add(station)
            data = self.stations[station]
            self.spawn_entity('challenge04_blocked_' + station, data['x'], data['y'], 'blocked', True)
        elif event.get('event') == 'RESET':
            for station in list(self.blocked):
                self.delete_entity('challenge04_blocked_' + station)
            self.blocked.clear()

    def publish_rviz_markers(self):
        array = MarkerArray()
        now = self.get_clock().now().to_msg()
        for idx, (station, data) in enumerate(self.stations.items()):
            blocked = station in self.blocked
            color = self.rgba('blocked' if blocked else data['kind'])
            disc = Marker()
            disc.header.frame_id = 'world'; disc.header.stamp = now
            disc.ns = 'challenge04_station_spots'; disc.id = idx
            disc.type = Marker.CYLINDER; disc.action = Marker.ADD
            disc.pose.position.x = float(data['x']); disc.pose.position.y = float(data['y']); disc.pose.position.z = 0.035
            disc.pose.orientation.w = 1.0
            disc.scale.x = 0.68; disc.scale.y = 0.68; disc.scale.z = 0.025
            disc.color.r, disc.color.g, disc.color.b, disc.color.a = color
            array.markers.append(disc)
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
