#!/usr/bin/env python3
"""Avaliador de tarefas da Prova 04 para ROS 2 Humble / Gazebo Classic."""
import copy
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from gazebo_msgs.msg import ModelStates
from std_srvs.srv import Trigger


class WarehouseEvaluator(Node):
    def __init__(self):
        super().__init__('challenge04_evaluator')
        self.declare_parameter('robot_name', 'student_robot')
        self.declare_parameter('arrival_tolerance', 0.65)
        self.declare_parameter('max_time_sec', 600.0)
        self.declare_parameter('dynamic_event_delay_sec', 45.0)
        self.declare_parameter('stations_file', '')
        self.declare_parameter('mission_file', '')
        self.robot_name = str(self.get_parameter('robot_name').value)
        self.arrival_tolerance = float(self.get_parameter('arrival_tolerance').value)
        self.max_time_sec = float(self.get_parameter('max_time_sec').value)
        self.dynamic_event_delay_sec = float(self.get_parameter('dynamic_event_delay_sec').value)
        self.stations = self._load_json(self.get_parameter('stations_file').value)
        self.mission_spec = self._load_json(self.get_parameter('mission_file').value)
        self.initial_tasks = copy.deepcopy(self.mission_spec['initial_tasks'])
        self.dynamic_tasks = copy.deepcopy(self.mission_spec['dynamic_tasks'])

        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mission_pub = self.create_publisher(String, '/challenge04/mission', latched)
        self.events_pub = self.create_publisher(String, '/challenge04/events', 50)
        self.score_pub = self.create_publisher(String, '/challenge04/score', latched)
        self.create_subscription(String, '/challenge04/commands', self.command_cb, 50)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.model_states_cb, 10)

        self.create_service(Trigger, '/challenge04/start', self.start_cb)
        self.create_service(Trigger, '/challenge04/reset', self.reset_cb)
        self.create_service(Trigger, '/challenge04/get_task', self.get_task_cb)
        self.create_service(Trigger, '/challenge04/get_mission', self.get_mission_cb)
        self.create_service(Trigger, '/challenge04/get_score', self.get_score_cb)

        self._reset_state()
        self.timer = self.create_timer(0.1, self.tick)
        self.publish_mission('INITIAL')
        self.publish_event({'event': 'READY', 'message': 'Aguardando /challenge04/start'})
        self.publish_score()
        self.get_logger().info('Prova 04: avaliador pronto. Robot model=%s' % self.robot_name)

    @staticmethod
    def _load_json(path):
        if not path:
            raise RuntimeError('Parametro de arquivo JSON nao informado')
        with open(path, 'r', encoding='utf-8') as f:
            return json.load(f)

    def _reset_state(self):
        self.started = False
        self.finished = False
        self.start_time = None
        self.robot_xy = None
        self.target_station = None
        self.arrived = False
        self.completed = set()
        self.carried_items = set()
        self.dynamic_sent = False
        self.blocked_stations = set()
        self.blocked_navigation_attempt = False
        self.initial_plan_submitted = False
        self.initial_plan_valid = False
        self.initial_plan_points = 0.0
        self.initial_route_ratio = None
        self.dynamic_plan_valid = False
        self.dynamic_route_ratio = None
        self.replan_acknowledged = False
        self.last_score = {}
        self.mission_version = 1

    def current_tasks(self):
        tasks = copy.deepcopy(self.initial_tasks)
        if self.dynamic_sent:
            for task in tasks:
                if task['id'] in ('T2', 'T4') and task['id'] not in self.completed:
                    task['station'] = 'PACK_B'
                    task['description'] += ' (redirecionada apos bloqueio de PACK_A)'
            tasks.extend(copy.deepcopy(self.dynamic_tasks))
        return tasks

    def task_by_id(self):
        return {task['id']: task for task in self.current_tasks()}

    def elapsed(self):
        return max(0.0, time.monotonic() - self.start_time) if self.start_time is not None else 0.0

    def _publish_json(self, publisher, payload):
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        publisher.publish(msg)

    def publish_event(self, payload):
        payload.setdefault('stamp_wall_sec', round(time.time(), 3))
        self._publish_json(self.events_pub, payload)

    def mission_payload(self):
        tasks = self.current_tasks()
        ready = []
        for task in tasks:
            if task['id'] not in self.completed and set(task['depends_on']).issubset(self.completed):
                if task['station'] not in self.blocked_stations:
                    ready.append(task['id'])
        return {
            'challenge': '04', 'version': self.mission_version,
            'phase': 'DYNAMIC' if self.dynamic_sent else 'INITIAL',
            'frame': 'world', 'stations': self.stations, 'tasks': tasks,
            'ready_tasks': ready, 'completed_tasks': sorted(self.completed),
            'blocked_stations': sorted(self.blocked_stations),
            'time_limit_sec': self.max_time_sec,
            'topics': {'commands': '/challenge04/commands', 'events': '/challenge04/events', 'score': '/challenge04/score'},
            'services': {'get_task': '/challenge04/get_task', 'get_mission': '/challenge04/get_mission'},
        }

    def publish_mission(self, reason):
        payload = self.mission_payload()
        payload['publication_reason'] = reason
        self._publish_json(self.mission_pub, payload)

    def start_cb(self, request, response):
        if self.finished:
            response.success = False
            response.message = 'A prova ja foi finalizada. Chame /challenge04/reset.'
            return response
        if not self.started:
            if self.robot_xy is None:
                response.success = False
                response.message = ('Modelo %s ainda nao foi encontrado em /gazebo/model_states. '
                                    'Confira robot_name e inicie/spawne o robo antes da prova.' % self.robot_name)
                return response
            self.started = True
            self.start_time = time.monotonic()
            self.publish_event({'event': 'STARTED', 'time_limit_sec': self.max_time_sec,
                                'dynamic_event_delay_sec': self.dynamic_event_delay_sec})
            self.publish_score()
        response.success = True
        response.message = 'Prova 04 iniciada; cronometro iniciado agora.'
        return response

    def reset_cb(self, request, response):
        self._reset_state()
        self.publish_mission('RESET')
        self.publish_event({'event': 'RESET'})
        self.publish_score()
        response.success = True
        response.message = 'Avaliador reiniciado. Chame /challenge04/start para iniciar o cronometro.'
        return response

    def get_task_cb(self, request, response):
        # A resposta inclui todas as tarefas pendentes e, separadamente, as que ja
        # estao liberadas pelas dependencias. A escolha de sequencia continua com a equipe.
        payload = self.mission_payload()
        payload['pending_tasks'] = [t for t in payload['tasks'] if t['id'] not in self.completed]
        response.success = True
        response.message = json.dumps(payload, ensure_ascii=False)
        return response

    def get_mission_cb(self, request, response):
        response.success = True
        response.message = json.dumps(self.mission_payload(), ensure_ascii=False)
        return response

    def get_score_cb(self, request, response):
        self.publish_score()
        response.success = True
        response.message = json.dumps(self.calculate_score(), ensure_ascii=False)
        return response

    def model_states_cb(self, msg):
        try:
            index = msg.name.index(self.robot_name)
            pose = msg.pose[index].position
            self.robot_xy = (float(pose.x), float(pose.y))
        except (ValueError, IndexError):
            self.robot_xy = None

    def command_cb(self, msg):
        try:
            command = json.loads(msg.data)
        except Exception as exc:
            self.publish_event({'event': 'COMMAND_REJECTED', 'reason': 'invalid_json', 'detail': str(exc)})
            return
        if not self.started or self.finished:
            self.publish_event({'event': 'COMMAND_REJECTED', 'reason': 'challenge_not_running'})
            return
        action = command.get('action')
        if action == 'navigate':
            self.handle_navigate(command)
        elif action == 'complete':
            self.handle_complete(str(command.get('task_id', '')))
        elif action == 'submit_plan':
            self.handle_submit_plan(command.get('task_order', []))
        elif action == 'replan_ack':
            self.replan_acknowledged = bool(self.dynamic_sent and self.dynamic_plan_valid and not self.blocked_navigation_attempt)
            self.publish_event({'event': 'REPLAN_ACKNOWLEDGED' if self.replan_acknowledged else 'REPLAN_ACK_REJECTED',
                                'reason': command.get('reason', ''),
                                'requires_valid_dynamic_plan': True})
            self.publish_score()
        else:
            self.publish_event({'event': 'COMMAND_REJECTED', 'reason': 'unknown_action', 'action': action})

    def handle_navigate(self, command):
        station = str(command.get('station', ''))
        if station not in self.stations:
            self.publish_event({'event': 'NAVIGATION_REJECTED', 'reason': 'unknown_station', 'station': station})
            return
        if station in self.blocked_stations:
            self.blocked_navigation_attempt = True
            self.publish_event({'event': 'NAVIGATION_REJECTED', 'reason': 'station_blocked', 'station': station})
            self.publish_score()
            return
        self.target_station = station
        self.arrived = False
        self.publish_event({'event': 'NAVIGATION_REQUESTED', 'station': station,
                            'x': self.stations[station]['x'], 'y': self.stations[station]['y']})

    def handle_submit_plan(self, task_order):
        if not isinstance(task_order, list) or not all(isinstance(x, str) for x in task_order):
            self.publish_event({'event': 'PLAN_REJECTED', 'reason': 'task_order_must_be_string_list'})
            return
        tasks = self.current_tasks()
        table = {t['id']: t for t in tasks}
        expected = {tid for tid in table if tid not in self.completed}
        order = list(task_order)
        unique = set(order)
        known = unique.issubset(table.keys())
        no_duplicates = len(unique) == len(order)
        covers_pending = unique == expected
        position = {tid: i for i, tid in enumerate(order)}
        dependency_edges = []
        valid_edges = 0
        for tid in expected:
            for dep in table[tid]['depends_on']:
                if dep in expected:
                    dependency_edges.append((dep, tid))
                    if dep in position and tid in position and position[dep] < position[tid]:
                        valid_edges += 1
                # Dependencia ya completada nao exige posicao no plano atual.
        edge_ratio = (valid_edges / len(dependency_edges)) if dependency_edges else 1.0
        coverage = (len(unique.intersection(expected)) / len(expected)) if expected else 1.0
        is_valid = known and no_duplicates and covers_pending and edge_ratio == 1.0
        if self.dynamic_sent:
            self.dynamic_plan_valid = is_valid
            self.replan_acknowledged = False
            self.dynamic_route_ratio = self.route_ratio(order, tasks) if is_valid else None
        else:
            self.initial_plan_submitted = True
            self.initial_plan_valid = is_valid
            self.initial_plan_points = 8.0 * coverage * edge_ratio * (1.0 if known and no_duplicates and unique.issubset(expected) else 0.0)
            self.initial_route_ratio = self.route_ratio(order, tasks) if is_valid else None
        self.publish_event({'event': 'PLAN_ACCEPTED' if is_valid else 'PLAN_INVALID',
                            'phase': 'DYNAMIC' if self.dynamic_sent else 'INITIAL',
                            'task_order': order, 'expected_pending': sorted(expected),
                            'coverage': round(coverage, 3), 'dependency_ratio': round(edge_ratio, 3),
                            'route_efficiency_ratio': round(self.dynamic_route_ratio if self.dynamic_sent and self.dynamic_route_ratio is not None else (self.initial_route_ratio or 0.0), 3)})
        self.publish_score()

    def route_ratio(self, order, tasks):
        """Ratio optimal/realized route length for a topologically valid task order."""
        if not order:
            return 1.0
        xy = self.robot_xy if self.robot_xy is not None else (self.stations['HOME']['x'], self.stations['HOME']['y'])
        actual = 0.0
        last = xy
        for task_id in order:
            task = next(t for t in tasks if t['id'] == task_id)
            point = (self.stations[task['station']]['x'], self.stations[task['station']]['y'])
            actual += math.hypot(point[0] - last[0], point[1] - last[1])
            last = point
        if actual < 1e-9:
            return 1.0
        pending = {t['id']: t for t in tasks if t['id'] in order}
        order_set = set(order)
        memo = {}
        def best(remaining, last_point):
            key = (remaining, round(last_point[0], 4), round(last_point[1], 4))
            if key in memo:
                return memo[key]
            if not remaining:
                return 0.0
            minimum = float('inf')
            already_done = set(self.completed)
            remaining_ids = set(remaining)
            for tid in remaining:
                task = pending[tid]
                if all(dep in already_done or dep not in order_set or dep not in remaining_ids for dep in task['depends_on']):
                    # A dep not in this plan must already have been completed; plan validity ensures that.
                    px = self.stations[task['station']]['x']
                    py = self.stations[task['station']]['y']
                    cost = math.hypot(px-last_point[0], py-last_point[1])
                    rest = set(remaining); rest.remove(tid)
                    minimum = min(minimum, cost + best(frozenset(rest), (px,py)))
            memo[key] = minimum
            return minimum
        optimum = best(frozenset(order), xy)
        if not math.isfinite(optimum):
            return 0.0
        return max(0.0, min(1.0, optimum / actual))

    def handle_complete(self, task_id):
        table = self.task_by_id()
        if task_id not in table:
            self.publish_event({'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': 'unknown_task'})
            return
        if task_id in self.completed:
            self.publish_event({'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': 'already_completed'})
            return
        task = table[task_id]
        missing = [dep for dep in task['depends_on'] if dep not in self.completed]
        if missing:
            self.publish_event({'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': 'dependencies_not_completed', 'missing': missing})
            return
        if self.target_station != task['station'] or not self.arrived:
            self.publish_event({'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': 'robot_not_at_task_station', 'required_station': task['station'], 'current_target': self.target_station})
            return
        if task['type'] == 'PICK':
            self.carried_items.add(task['item'])
        elif task['type'] == 'DELIVER':
            if task['item'] not in self.carried_items:
                self.publish_event({'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': 'item_not_picked', 'item': task['item']})
                return
            self.carried_items.remove(task['item'])
        elif task['type'] != 'INSPECT':
            self.publish_event({'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': 'unsupported_task_type'})
            return
        self.completed.add(task_id)
        self.publish_event({'event': 'TASK_COMPLETED', 'task_id': task_id, 'type': task['type'],
                            'station': task['station'], 'item': task['item']})
        self.publish_mission('TASK_COMPLETED')
        self.publish_score()

    def trigger_dynamic_event(self):
        self.dynamic_sent = True
        self.mission_version = 2
        self.blocked_stations.add('PACK_A')
        if self.target_station == 'PACK_A':
            self.target_station = None
            self.arrived = False
        self.publish_mission('DYNAMIC_UPDATE')
        self.publish_event({'event': 'DYNAMIC_CHANGE', 'blocked_station': 'PACK_A',
                            'rerouted_pending_tasks': {'T2': 'PACK_B', 'T4': 'PACK_B'},
                            'added_tasks': ['T6', 'T7'],
                            'message': 'PACK_A interditada; replaneje as entregas pendentes para PACK_B e inclua T6/T7.'})
        self.publish_score()

    def tick(self):
        if not self.started or self.finished:
            return
        if self.robot_xy is not None and self.target_station and not self.arrived:
            station = self.stations[self.target_station]
            dist = math.hypot(self.robot_xy[0] - station['x'], self.robot_xy[1] - station['y'])
            if dist <= self.arrival_tolerance:
                self.arrived = True
                self.publish_event({'event': 'ARRIVED', 'station': self.target_station, 'distance_m': round(dist, 3)})
        elapsed = self.elapsed()
        if not self.dynamic_sent and elapsed >= self.dynamic_event_delay_sec:
            self.trigger_dynamic_event()
        if elapsed >= self.max_time_sec:
            self.finish('TIME_LIMIT')
        elif self.dynamic_sent and len(self.completed) == len(self.initial_tasks) + len(self.dynamic_tasks):
            self.finish('COMPLETED')

    def calculate_score(self):
        task_execution = 8.0 * len(self.completed) / 7.0
        planning = self.initial_plan_points if self.initial_plan_submitted else 0.0
        # 2 pontos para otimizacao do plano inicial e 3 para o plano refeito apos o evento.
        route_efficiency = 2.0 * (self.initial_route_ratio or 0.0) + 3.0 * (self.dynamic_route_ratio or 0.0)
        dynamic_replanning = 6.0 if (self.dynamic_sent and self.dynamic_plan_valid and self.replan_acknowledged and not self.blocked_navigation_attempt) else 0.0
        time_efficiency = 3.0 * max(0.0, min(1.0, 1.0 - self.elapsed() / self.max_time_sec)) if self.max_time_sec > 0 else 0.0
        components = {
            'task_planning_and_dependency_validity': round(planning, 2),
            'route_sequence_efficiency': round(route_efficiency, 2),
            'operation_execution': round(task_execution, 2),
            'dynamic_replanning': round(dynamic_replanning, 2),
            'time_efficiency': round(time_efficiency, 2),
        }
        total = sum(components.values())
        return {
            'challenge': '04', 'completed_tasks': sorted(self.completed),
            'pending_tasks': sorted(set(t['id'] for t in self.current_tasks()) - self.completed),
            'elapsed_sec': round(self.elapsed(), 2), 'components': components,
            'total': round(min(30.0, total), 2), 'maximum': 30.0,
            'initial_plan_valid': self.initial_plan_valid,
            'dynamic_plan_valid': self.dynamic_plan_valid,
            'replan_acknowledged': self.replan_acknowledged,
            'blocked_navigation_attempt': self.blocked_navigation_attempt,
            'finished': self.finished,
        }

    def publish_score(self):
        self.last_score = self.calculate_score()
        self._publish_json(self.score_pub, self.last_score)

    def finish(self, reason):
        if self.finished:
            return
        self.finished = True
        score = self.calculate_score()
        score['finish_reason'] = reason
        self.last_score = score
        self._publish_json(self.score_pub, score)
        self.publish_event({'event': 'FINISHED', 'reason': reason, 'score': score})
        self.get_logger().info('Prova 04 finalizada: %s - %.2f/30' % (reason, score['total']))


def main(args=None):
    rclpy.init(args=args)
    node = WarehouseEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
