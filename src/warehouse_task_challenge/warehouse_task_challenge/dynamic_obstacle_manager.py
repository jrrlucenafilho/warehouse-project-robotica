#!/usr/bin/env python3
"""Move dynamic, collision-enabled warehouse obstacles through Gazebo Classic.

The models are inserted into the patched world SDF by arena.launch.py. This
node moves them with gazebo_ros_state/SetEntityState. Motion starts on the
challenge STARTED event and returns to the initial poses on RESET.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from gazebo_msgs.srv import SetEntityState


class DynamicObstacleManager(Node):
    def __init__(self):
        super().__init__('challenge04_dynamic_obstacle_manager')
        self.declare_parameter('obstacles_file', '')
        self.declare_parameter('service_name', '/gazebo/set_entity_state')
        self.declare_parameter('color_logs', True)
        self.data = self._load_json(str(self.get_parameter('obstacles_file').value))
        self.service_name = str(self.get_parameter('service_name').value)
        self.color_logs = bool(self.get_parameter('color_logs').value)
        self.entities = self.data['entities']
        self.update_rate = max(2.0, min(20.0, float(self.data.get('update_rate_hz', 10.0))))
        self.client = self.create_client(SetEntityState, self.service_name)
        self.active = False
        self.motion_start = None
        self.pending = {entity['name']: False for entity in self.entities}
        self.reset_pending = set()
        self.logged_unavailable = False
        self.logged_active = False
        self.events_sub = self.create_subscription(String, '/challenge04/events', self.event_cb, 50)
        self.status_pub = self.create_publisher(String, '/challenge04/dynamic_obstacles/state', 10)
        self.timer = self.create_timer(1.0 / self.update_rate, self.tick)
        self.log_info(
            'Gerenciador de obstaculos dinamicos pronto: %d modelos, servico=%s, %.1f Hz' %
            (len(self.entities), self.service_name, self.update_rate))

    def _tagged_message(self, message):
        # Each severity has a fixed rclpy call site (INFO and WARN are never
        # dispatched through the same source line).
        prefix = '\033[93m[OBSTACULOS]\033[0m ' if self.color_logs else '[OBSTACULOS] '
        return prefix + str(message)

    def log_info(self, message):
        self.get_logger().info(self._tagged_message(message))

    def log_warning(self, message):
        self.get_logger().warning(self._tagged_message(message))

    @staticmethod
    def _load_json(path):
        if not path:
            raise RuntimeError('Parametro obstacles_file nao informado')
        with open(path, 'r', encoding='utf-8') as stream:
            return json.load(stream)

    def event_cb(self, msg):
        try:
            event = json.loads(msg.data).get('event')
        except Exception:
            return
        if event == 'STARTED':
            self.motion_start = time.monotonic()
            self.active = True
            self.logged_active = False
            self.log_info('Obstaculos dinamicos ativados com o inicio da prova.')
        elif event == 'RESET':
            self.active = False
            self.motion_start = None
            self.reset_pending = {entity['name'] for entity in self.entities}
            self.log_info('Reset recebido: retornando obstaculos as poses iniciais.')

    @staticmethod
    def _triangle_position(start, end, speed, elapsed):
        dx, dy = end[0] - start[0], end[1] - start[1]
        length = math.hypot(dx, dy)
        if length < 1e-6:
            return start[0], start[1], 0.0, 0.0, 0.0
        distance = (max(0.0, elapsed) * speed) % (2.0 * length)
        if distance <= length:
            fraction, direction = distance / length, 1.0
        else:
            fraction, direction = (2.0 * length - distance) / length, -1.0
        x = start[0] + fraction * dx
        y = start[1] + fraction * dy
        vx = direction * speed * dx / length
        vy = direction * speed * dy / length
        yaw = math.atan2(vy, vx) if abs(vx) + abs(vy) > 1e-6 else 0.0
        return x, y, vx, vy, yaw

    def _send_state(self, entity, x, y, vx, vy, yaw, reset=False):
        name = entity['name']
        if self.pending[name]:
            return
        if not self.client.service_is_ready():
            if not self.logged_unavailable:
                self.log_warning(
                    'Aguardando %s. Confirme que libgazebo_ros_state.so esta ativo no mundo.' % self.service_name)
                self.logged_unavailable = True
            return
        req = SetEntityState.Request()
        req.state.name = name
        req.state.reference_frame = 'world'
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = float(entity['z'])
        req.state.pose.orientation.x = 0.0
        req.state.pose.orientation.y = 0.0
        req.state.pose.orientation.z = math.sin(yaw / 2.0)
        req.state.pose.orientation.w = math.cos(yaw / 2.0)
        req.state.twist.linear.x = 0.0 if reset else float(vx)
        req.state.twist.linear.y = 0.0 if reset else float(vy)
        req.state.twist.linear.z = 0.0
        req.state.twist.angular.x = 0.0
        req.state.twist.angular.y = 0.0
        req.state.twist.angular.z = 0.0
        self.pending[name] = True
        future = self.client.call_async(req)
        future.add_done_callback(lambda result, entity_name=name: self._service_done(result, entity_name))

    def _service_done(self, future, name):
        self.pending[name] = False
        try:
            response = future.result()
            if not response.success:
                self.log_warning('Gazebo recusou SetEntityState para %s.' % name)
            else:
                self.logged_unavailable = False
                self.reset_pending.discard(name)
        except Exception as exc:
            self.log_warning('Falha ao mover %s: %s' % (name, exc))

    def tick(self):
        if not self.client.service_is_ready():
            if not self.logged_unavailable:
                self.log_warning('Esperando o servico Gazebo %s.' % self.service_name)
                self.logged_unavailable = True
            return
        if self.reset_pending:
            for entity in self.entities:
                if entity['name'] in self.reset_pending:
                    x, y = entity['start']
                    self._send_state(entity, x, y, 0.0, 0.0, 0.0, reset=True)
            return
        if not self.active or self.motion_start is None:
            return
        elapsed = time.monotonic() - self.motion_start
        telemetry = {'active': True, 'elapsed_sec': round(elapsed, 2), 'entities': []}
        for entity in self.entities:
            x, y, vx, vy, yaw = self._triangle_position(
                entity['start'], entity['end'], float(entity['speed_mps']), elapsed)
            telemetry['entities'].append({
                'name': entity['name'], 'x': round(x, 3), 'y': round(y, 3),
                'vx': round(vx, 3), 'vy': round(vy, 3),
                'speed_mps': float(entity['speed_mps'])})
            self._send_state(entity, x, y, vx, vy, yaw, reset=False)
        msg = String()
        msg.data = json.dumps(telemetry, ensure_ascii=False)
        self.status_pub.publish(msg)
        if not self.logged_active:
            self.log_info('Rotas dos obstaculos iniciadas; veja /challenge04/dynamic_obstacles/state.')
            self.logged_active = True


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstacleManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
