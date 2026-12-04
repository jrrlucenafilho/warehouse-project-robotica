#!/usr/bin/env python3
"""Avaliador de tarefas da Prova 04 para ROS 2 Humble / Gazebo Classic."""
import copy
import json
import math
import secrets
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from gazebo_msgs.msg import ModelStates
from std_srvs.srv import Trigger

from .scenario_generator import generate_randomized_scenario


class WarehouseEvaluator(Node):
    def __init__(self):
        super().__init__('challenge04_evaluator')
        self.declare_parameter('robot_name', 'student_robot')
        self.declare_parameter('arrival_tolerance', 0.65)
        self.declare_parameter('max_time_sec', 600.0)
        self.declare_parameter('dynamic_event_delay_sec', 45.0)
        self.declare_parameter('dynamic_event_enabled', True)
        self.declare_parameter('stations_file', '')
        self.declare_parameter('mission_file', '')
        self.declare_parameter('randomize_mission', False)
        self.declare_parameter('random_seed', -1)
        self.declare_parameter('position_jitter_m', 0.25)
        self.declare_parameter('mapping_mode', False)
        self.declare_parameter('verbose', False)
        self.declare_parameter('color_logs', True)
        self.declare_parameter('verbose_state_period_sec', 2.0)
        self.declare_parameter('visual_debug', True)
        self.declare_parameter('require_plan_submission', True)
        self.robot_name = str(self.get_parameter('robot_name').value)
        self.verbose = bool(self.get_parameter('verbose').value)
        self.color_logs = bool(self.get_parameter('color_logs').value)
        self.visual_debug = bool(self.get_parameter('visual_debug').value)
        self.require_plan_submission = bool(self.get_parameter('require_plan_submission').value)
        self.verbose_state_period_sec = max(0.5, float(self.get_parameter('verbose_state_period_sec').value))
        # Telemetria de /gazebo/model_states para diagnostico.
        self.model_states_message_count = 0
        self.last_model_states_rx = None
        self.robot_model_seen = False
        self.last_verbose_state_log = 0.0
        self.last_model_names = []
        self.arrival_tolerance = float(self.get_parameter('arrival_tolerance').value)
        self.max_time_sec = float(self.get_parameter('max_time_sec').value)
        self.dynamic_event_delay_sec = float(self.get_parameter('dynamic_event_delay_sec').value)
        self.dynamic_event_enabled = bool(self.get_parameter('dynamic_event_enabled').value)
        self.mapping_mode = bool(self.get_parameter('mapping_mode').value)
        static_stations = self._load_json(self.get_parameter('stations_file').value)
        static_mission = self._load_json(self.get_parameter('mission_file').value)
        self.randomize_mission = bool(self.get_parameter('randomize_mission').value)
        configured_seed = int(self.get_parameter('random_seed').value)
        self.position_jitter_m = max(0.0, min(0.60, float(self.get_parameter('position_jitter_m').value)))
        self.random_seed_used = None
        if self.randomize_mission:
            self.random_seed_used = configured_seed if configured_seed >= 0 else secrets.randbits(31)
            self.stations, self.mission_spec, self.randomization_metadata = generate_randomized_scenario(
                static_stations, static_mission, self.random_seed_used, self.position_jitter_m)
        else:
            self.stations = static_stations
            self.mission_spec = static_mission
            self.randomization_metadata = {'mode': 'STATIC', 'seed': None}
        self.initial_tasks = copy.deepcopy(self.mission_spec['initial_tasks'])
        self.dynamic_tasks = copy.deepcopy(self.mission_spec['dynamic_tasks'])
        self.dynamic_event_spec = copy.deepcopy(self.mission_spec.get('dynamic_event', {}))
        self.dynamic_blocked_station = str(self.dynamic_event_spec.get('blocked_station', 'PACK_A'))
        self.dynamic_reroute = dict(self.dynamic_event_spec.get('reroute', {'T2': 'PACK_B', 'T4': 'PACK_B'}))

        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mission_pub = self.create_publisher(String, '/challenge04/mission', latched)
        self.events_pub = self.create_publisher(String, '/challenge04/events', 50)
        self.score_pub = self.create_publisher(String, '/challenge04/score', latched)
        self.visual_objective_pub = self.create_publisher(String, '/challenge04/visual_objective', latched)
        self.create_subscription(String, '/challenge04/commands', self.command_cb, 50)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.model_states_cb, 10)

        self.create_service(Trigger, '/challenge04/start', self.start_cb)
        self.create_service(Trigger, '/challenge04/reset', self.reset_cb)
        self.create_service(Trigger, '/challenge04/get_task', self.get_task_cb)
        self.create_service(Trigger, '/challenge04/get_mission', self.get_mission_cb)
        self.create_service(Trigger, '/challenge04/get_score', self.get_score_cb)

        self._reset_state()
        if not self.require_plan_submission:
            self.activate_automatic_plan('INITIAL', publish_event=False)
        self.timer = self.create_timer(0.1, self.tick)
        self.publish_mission('INITIAL')
        self.publish_event({'event': 'READY', 'message': 'Aguardando /challenge04/start'})
        self.publish_score()
        self.publish_visual_objective('INITIALIZED')
        self.log_info('Prova 04: avaliador pronto. Robot model=%s' % self.robot_name)
        self.log_info('Submissao de plano: %s.' %
                               ('OBRIGATORIA (planejamento da equipe)' if self.require_plan_submission else 'DESATIVADA (modo de analise do avaliador)'))
        self.log_info('Evento logistico automatico: %s.' %
                               ('ATIVADO' if self.dynamic_event_enabled else 'DESATIVADO (somente missao inicial)'))
        self.log_info('Modo de mapeamento: %s.' % ('ATIVADO - sem obstaculos dinamicos' if self.mapping_mode else 'desativado'))
        self.log_info('Cenario: %s%s.' % (
            self.randomization_metadata.get('mode'),
            (' | seed=%s | jitter_max=%.2f m' % (self.random_seed_used, self.position_jitter_m))
            if self.randomize_mission else ' (configuracao estatica)'))
        self.log_info('Modo verbose: %s (periodo de estado: %.1f s)' %
                               ('ATIVADO' if self.verbose else 'desativado', self.verbose_state_period_sec))
        self.vlog('Assinatura ativa em /gazebo/model_states; aguardando o modelo %r.' % self.robot_name)

    def _tagged_message(self, message):
        # Only formats the message. Each severity below calls rclpy at its own
        # distinct source location; do not dispatch logger methods dynamically.
        prefix = '\033[96m[AVALIADOR]\033[0m ' if self.color_logs else '[AVALIADOR] '
        return prefix + str(message)

    def log_info(self, message):
        self.get_logger().info(self._tagged_message(message))

    def log_warning(self, message):
        self.get_logger().warning(self._tagged_message(message))

    def log_error(self, message):
        self.get_logger().error(self._tagged_message(message))

    def log_debug(self, message):
        self.get_logger().debug(self._tagged_message(message))

    def vlog(self, message):
        if self.verbose:
            self.log_info('[VERBOSE] ' + str(message))

    def log_robot_state_status(self, force=False):
        """Informa se o avaliador esta recebendo o estado e localizando o modelo do robo."""
        if not self.verbose:
            return
        now = time.monotonic()
        if not force and now - self.last_verbose_state_log < self.verbose_state_period_sec:
            return
        self.last_verbose_state_log = now
        evaluator_state = 'FINALIZADO' if self.finished else ('EXECUTANDO' if self.started else 'AGUARDANDO_START')
        phase = 'DINAMICA' if self.dynamic_sent else 'INICIAL'
        task_total = len(self.initial_tasks) + (len(self.dynamic_tasks) if self.dynamic_sent else 0)
        self.log_info(
            '[VERBOSE][EVALUATOR] estado=%s fase=%s tarefas=%d/%d alvo=%s chegada=%s tempo=%.1f/%.1f s.' %
            (evaluator_state, phase, len(self.completed), task_total,
             self.target_station or '-', 'sim' if self.arrived else 'nao',
             self.elapsed(), self.max_time_sec)
        )
        if self.last_model_states_rx is None:
            self.log_warning('[VERBOSE][ROBOT_STATE] AINDA NAO RECEBEU /gazebo/model_states. O avaliador NAO esta lendo a pose do robo.')
            return
        age = now - self.last_model_states_rx
        if age > max(1.0, 2.0 * self.verbose_state_period_sec):
            self.log_warning('[VERBOSE][ROBOT_STATE] /gazebo/model_states sem atualizacao ha %.1f s (mensagens=%d).' % (age, self.model_states_message_count))
            return
        if not self.robot_model_seen or self.robot_xy is None:
            names = ', '.join(self.last_model_names[:8]) or '(lista vazia)'
            suffix = ' ...' if len(self.last_model_names) > 8 else ''
            self.log_warning('[VERBOSE][ROBOT_STATE] RECEBENDO ModelStates, mas robot_name=%r NAO foi encontrado. Modelos: %s%s' % (self.robot_name, names, suffix))
            return
        self.log_info('[VERBOSE][ROBOT_STATE] OK: LENDO pose de %r: x=%.3f m, y=%.3f m | mensagens=%d, idade=%.2f s.' % (self.robot_name, self.robot_xy[0], self.robot_xy[1], self.model_states_message_count, age))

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
        if not hasattr(self, 'robot_xy'):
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
        self.active_plan_order = []
        self.replan_acknowledged = False
        self.last_score = {}
        self.mission_version = 1

    def current_tasks(self):
        tasks = copy.deepcopy(self.initial_tasks)
        if self.dynamic_sent:
            for task in tasks:
                destination = self.dynamic_reroute.get(task['id'])
                if destination and task['id'] not in self.completed:
                    task['station'] = destination
                    task['description'] += ' (redirecionada apos bloqueio de %s)' % self.dynamic_blocked_station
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
            'dynamic_event_enabled': self.dynamic_event_enabled,
            'scenario': copy.deepcopy(self.randomization_metadata),
            'mapping_mode': self.mapping_mode,
            'require_plan_submission': self.require_plan_submission,
            'evaluation_mode': 'TEAM_PLANNING' if self.require_plan_submission else 'EVALUATOR_ONLY',
            'topics': {'commands': '/challenge04/commands', 'events': '/challenge04/events', 'score': '/challenge04/score', 'visual_objective': '/challenge04/visual_objective'},
            'services': {'get_task': '/challenge04/get_task', 'get_mission': '/challenge04/get_mission'},
            'automatic_reference_order': list(self.active_plan_order) if not self.require_plan_submission else None,
        }

    def publish_mission(self, reason):
        payload = self.mission_payload()
        payload['publication_reason'] = reason
        self._publish_json(self.mission_pub, payload)

    def visual_objective_payload(self, reason='STATE_UPDATE'):
        """Build a human-readable description of the next mission objective."""
        def result(mode, status, station, lines, task=None, visible=True):
            station_data = self.stations.get(station, self.stations.get('HOME', {'x': 0.0, 'y': 0.0}))
            return {
                'visible': bool(visible), 'mode': mode, 'status': status,
                'task_id': task.get('id') if task else None,
                'task_type': task.get('type') if task else mode,
                'item': task.get('item') if task else None,
                'station': station, 'x': float(station_data['x']), 'y': float(station_data['y']),
                'lines': lines, 'mission_version': self.mission_version,
                'publication_reason': reason,
            }

        if self.finished:
            station = self.target_station if self.target_station in self.stations else 'HOME'
            return result('DONE', 'FINISHED', station, ['MISSION DONE', 'ALL TASKS OK', 'STOP'], visible=False)
        if not self.started:
            return result('IDLE', 'WAITING_START', 'HOME', ['START TO BEGIN', 'MISSION READY', 'AT HOME'], visible=False)
        if self.require_plan_submission and self.dynamic_sent and not self.dynamic_plan_valid:
            blocked = self.dynamic_blocked_station
            return result('REPLAN', 'REPLAN_REQUIRED', blocked, [blocked.replace('_', '-') + ' BLOCKED', 'REPLAN MISSION', 'GET NEW PLAN'], visible=False)
        if self.require_plan_submission and not self.dynamic_sent and not self.initial_plan_valid:
            status = 'PLAN_INVALID' if self.initial_plan_submitted else 'PLAN_REQUIRED'
            lines = ['FIX TASK PLAN', 'CHECK DEPEND', 'SUBMIT AGAIN'] if self.initial_plan_submitted else ['SUBMIT PLAN', 'SELECT TASKS', 'GET MISSION']
            return result('PLAN', status, 'HOME', lines, visible=False)

        tasks = self.current_tasks()
        table = {task['id']: task for task in tasks}
        pending = {task['id']: task for task in tasks if task['id'] not in self.completed}
        ready = [task for task in tasks if task['id'] in pending and
                 set(task.get('depends_on', [])).issubset(self.completed)]
        ordered_pending = [table[tid] for tid in self.active_plan_order if tid in table and tid in pending]
        # The first non-completed task in the accepted/automatic order is the
        # authoritative visual objective. This prevents an old target_station
        # value from leaving the circle at a station that is no longer next.
        task = ordered_pending[0] if ordered_pending else None
        if task is None and self.target_station:
            at_target = [t for t in tasks if t['id'] in pending and t['station'] == self.target_station]
            at_target_ready = [t for t in at_target if set(t.get('depends_on', [])).issubset(self.completed)]
            task = at_target_ready[0] if at_target_ready else (at_target[0] if at_target else None)
        if task is None and ready:
            task = ready[0]
        if task is None:
            if not pending:
                station = self.target_station if self.target_station in self.stations else 'HOME'
                return result('DONE', 'ALL_TASKS_COMPLETED', station, ['ALL TASKS DONE', 'MISSION COMPLETE', 'WAIT EVENT'], visible=False)
            return result('PLAN', 'PLAN_INCOMPLETE', 'HOME', ['CHECK TASK PLAN', 'WAIT DEPENDENCY', 'GET MISSION'], visible=False)

        station = task['station']
        action = {'PICK': 'PICK', 'DELIVER': 'DELIVER', 'INSPECT': 'INSPECT'}.get(task['type'], task['type'])
        is_current_target = self.target_station == station
        if is_current_target and self.arrived:
            status, first = 'ARRIVED', 'ARRIVED'
            second = ('%s %s' % (action, task['item'])) if task.get('item') else 'DO INSPECTION'
        else:
            status = 'NAVIGATING' if is_current_target else 'NEXT_OBJECTIVE'
            first = 'NEXT %s' % action
            second = ('ITEM %s' % task['item']) if task.get('item') else 'DO INSPECTION'
        return result(task['type'], status, station,
                      [first, second, 'AT %s' % station.replace('_', '-')], task)

    def publish_visual_objective(self, reason='STATE_UPDATE'):
        if not self.visual_debug:
            return
        payload = self.visual_objective_payload(reason)
        self._publish_json(self.visual_objective_pub, payload)
        self.vlog('Objetivo visual: %s em %s (%s).' %
                  (payload.get('task_id') or payload.get('mode'), payload.get('station'), payload.get('status')))

    def start_cb(self, request, response):
        self.vlog('Servico /challenge04/start solicitado.')
        if self.finished:
            response.success = False
            response.message = 'A prova ja foi finalizada. Chame /challenge04/reset.'
            return response
        if not self.started:
            if self.robot_xy is None or not self.robot_model_seen:
                response.success = False
                response.message = ('Modelo %s ainda nao esta sendo lido em /gazebo/model_states. '
                                    'Confira robot_name, gazebo_ros_state e inicie/spawne o robo antes da prova.' % self.robot_name)
                self.log_warning('[START] Inicio recusado: pose do modelo %r indisponivel.' % self.robot_name)
                self.log_robot_state_status(force=True)
                return response
            self.started = True
            self.start_time = time.monotonic()
            self.publish_event({'event': 'STARTED', 'time_limit_sec': self.max_time_sec,
                                'dynamic_event_enabled': self.dynamic_event_enabled,
                                'dynamic_event_delay_sec': self.dynamic_event_delay_sec if self.dynamic_event_enabled else None,
                                'scenario': copy.deepcopy(self.randomization_metadata)})
            if not self.require_plan_submission:
                # Recompute from the robot's measured Gazebo pose at the actual start.
                self.activate_automatic_plan('INITIAL', publish_event=True)
                self.publish_mission('AUTO_PLAN_CREATED')
            self.publish_score()
            self.publish_visual_objective('STARTED')
            self.vlog('Cronometro iniciado; pose inicial=(%.3f, %.3f).' % self.robot_xy)
        response.success = True
        response.message = 'Prova 04 iniciada; cronometro iniciado agora.'
        return response

    def reset_cb(self, request, response):
        self.vlog('Servico /challenge04/reset solicitado.')
        self._reset_state()
        if not self.require_plan_submission:
            self.activate_automatic_plan('INITIAL', publish_event=False)
        self.publish_mission('RESET')
        self.publish_event({'event': 'RESET'})
        self.publish_score()
        self.publish_visual_objective('RESET')
        response.success = True
        response.message = 'Avaliador reiniciado. Chame /challenge04/start para iniciar o cronometro.'
        self.vlog('Estado da prova reiniciado; aguardando /challenge04/start.')
        self.log_robot_state_status(force=True)
        return response

    def get_task_cb(self, request, response):
        self.vlog('Consulta /challenge04/get_task; tarefas concluidas=%s.' % sorted(self.completed))
        # A resposta inclui todas as tarefas pendentes e, separadamente, as que ja
        # estao liberadas pelas dependencias. A escolha de sequencia continua com a equipe.
        payload = self.mission_payload()
        payload['pending_tasks'] = [t for t in payload['tasks'] if t['id'] not in self.completed]
        response.success = True
        response.message = json.dumps(payload, ensure_ascii=False)
        return response

    def get_mission_cb(self, request, response):
        self.vlog('Consulta /challenge04/get_mission; versao=%d.' % self.mission_version)
        response.success = True
        response.message = json.dumps(self.mission_payload(), ensure_ascii=False)
        return response

    def get_score_cb(self, request, response):
        self.vlog('Consulta /challenge04/get_score.')
        self.publish_score()
        response.success = True
        response.message = json.dumps(self.calculate_score(), ensure_ascii=False)
        return response

    def model_states_cb(self, msg):
        self.model_states_message_count += 1
        self.last_model_states_rx = time.monotonic()
        self.last_model_names = list(msg.name)
        try:
            index = msg.name.index(self.robot_name)
            pose = msg.pose[index].position
            self.robot_xy = (float(pose.x), float(pose.y))
            self.robot_model_seen = True
        except (ValueError, IndexError):
            self.robot_xy = None
            self.robot_model_seen = False

    def command_cb(self, msg):
        self.vlog('Comando recebido em /challenge04/commands: %s' % msg.data)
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
            requested_task_id = str(command.get('task_id', '')).strip()
            if requested_task_id.upper() in ('CURRENT', 'ACTIVE'):
                active_task = self.current_objective_task()
                if active_task is None:
                    self.log_warning('Comando complete CURRENT recebido, mas nao existe tarefa ativa no objetivo atual.')
                    self.publish_event({'event': 'TASK_REJECTED', 'task_id': requested_task_id,
                                        'reason': 'no_current_objective'})
                    return
                self.vlog('Alias CURRENT resolvido para %s (%s em %s).' %
                          (active_task['id'], active_task['type'], active_task['station']))
                requested_task_id = active_task['id']
            self.handle_complete(requested_task_id)
        elif action == 'submit_plan':
            self.handle_submit_plan(command.get('task_order', []))
        elif action == 'replan_ack':
            if not self.require_plan_submission:
                self.publish_event({'event': 'REPLAN_ACK_NOT_REQUIRED',
                                    'reason': 'automatic_reference_plan_mode',
                                    'accepted': bool(self.dynamic_sent and self.dynamic_plan_valid)})
            else:
                self.replan_acknowledged = bool(self.dynamic_sent and self.dynamic_plan_valid and not self.blocked_navigation_attempt)
                self.publish_event({'event': 'REPLAN_ACKNOWLEDGED' if self.replan_acknowledged else 'REPLAN_ACK_REJECTED',
                                    'reason': command.get('reason', ''),
                                    'requires_valid_dynamic_plan': True})
                self.publish_score()
                self.publish_visual_objective('REPLAN_ACK')
        else:
            self.publish_event({'event': 'COMMAND_REJECTED', 'reason': 'unknown_action', 'action': action})

    def handle_navigate(self, command):
        station = str(command.get('station', ''))
        self.vlog('Pedido de navegacao para %s; pose atual=%s.' % (station, self.robot_xy))
        if station not in self.stations:
            self.publish_event({'event': 'NAVIGATION_REJECTED', 'reason': 'unknown_station', 'station': station})
            return
        if station in self.blocked_stations:
            self.blocked_navigation_attempt = True
            self.publish_event({'event': 'NAVIGATION_REJECTED', 'reason': 'station_blocked', 'station': station})
            self.publish_score()
            return
        if not self.require_plan_submission and self.target_station and station != self.target_station:
            self.publish_event({'event': 'NAVIGATION_REJECTED', 'reason': 'automatic_sequence_target_mismatch',
                                'station': station, 'expected_station': self.target_station})
            return
        if not self.require_plan_submission and self.target_station is None:
            self.publish_event({'event': 'NAVIGATION_REJECTED', 'reason': 'no_pending_automatic_objective',
                                'station': station})
            return
        self.target_station = station
        self.arrived = False
        self.publish_event({'event': 'NAVIGATION_REQUESTED', 'station': station,
                            'x': self.stations[station]['x'], 'y': self.stations[station]['y']})
        self.publish_visual_objective('NAVIGATION_REQUESTED')

    def shortest_dependency_order(self, tasks):
        """Return a shortest feasible station sequence for all pending tasks."""
        table = {task['id']: task for task in tasks}
        pending = frozenset(tid for tid in table if tid not in self.completed)
        if not pending:
            return []
        home = self.robot_xy if self.robot_xy is not None else (
            float(self.stations['HOME']['x']), float(self.stations['HOME']['y']))
        memo = {}

        def solve(remaining, last_id):
            key = (remaining, last_id)
            if key in memo:
                return memo[key]
            if not remaining:
                return (0.0, [])
            if last_id is None:
                last_xy = home
            else:
                last_station = table[last_id]['station']
                last_xy = (float(self.stations[last_station]['x']), float(self.stations[last_station]['y']))
            already_selected = set(pending) - set(remaining)
            done = set(self.completed) | already_selected
            best_cost = float('inf')
            best_order = []
            for task_id in sorted(remaining):
                task = table[task_id]
                if not set(task.get('depends_on', [])).issubset(done):
                    continue
                station = task['station']
                point = (float(self.stations[station]['x']), float(self.stations[station]['y']))
                leg = math.hypot(point[0] - last_xy[0], point[1] - last_xy[1])
                rest_cost, rest_order = solve(frozenset(set(remaining) - {task_id}), task_id)
                total = leg + rest_cost
                if total < best_cost:
                    best_cost = total
                    best_order = [task_id] + rest_order
            memo[key] = (best_cost, best_order)
            return memo[key]

        _, order = solve(pending, None)
        return order

    def activate_automatic_plan(self, phase, publish_event=True):
        """Use an evaluator-generated valid route when team plan submission is disabled."""
        tasks = self.current_tasks()
        order = self.shortest_dependency_order(tasks)
        valid = len(order) == sum(1 for task in tasks if task['id'] not in self.completed)
        if phase == 'DYNAMIC':
            self.dynamic_plan_valid = valid
            self.dynamic_route_ratio = self.route_ratio(order, tasks) if valid else 0.0
            self.replan_acknowledged = valid and not self.blocked_navigation_attempt
        else:
            self.initial_plan_submitted = True
            self.initial_plan_valid = valid
            self.initial_plan_points = 8.0 if valid else 0.0
            self.initial_route_ratio = self.route_ratio(order, tasks) if valid else 0.0
        self.active_plan_order = list(order) if valid else []
        if self.active_plan_order:
            next_task = next(task for task in tasks if task['id'] == self.active_plan_order[0])
            self.target_station = next_task['station']
            self.arrived = False
        else:
            self.target_station = None
            self.arrived = False
        if publish_event:
            self.publish_event({'event': 'PLAN_AUTO_ACCEPTED' if valid else 'PLAN_AUTO_FAILED',
                                'phase': phase, 'task_order': order,
                                'route_efficiency_ratio': round((self.dynamic_route_ratio if phase == 'DYNAMIC' else self.initial_route_ratio) or 0.0, 3),
                                'message': 'Sequencia de referencia calculada pelo avaliador.'})
        self.vlog('Plano automatico %s: %s.' % ('aceito' if valid else 'falhou', order))

    def handle_submit_plan(self, task_order):
        if not self.require_plan_submission:
            self.publish_event({'event': 'PLAN_SUBMISSION_IGNORED',
                                'reason': 'automatic_reference_plan_mode',
                                'message': 'Envio de plano desativado; o avaliador seleciona a sequencia de referencia.'})
            return
        self.vlog('Plano recebido (%s): %s.' % ('dinamico' if self.dynamic_sent else 'inicial', task_order))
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
            self.active_plan_order = list(order) if is_valid else []
        else:
            self.initial_plan_submitted = True
            self.initial_plan_valid = is_valid
            self.initial_plan_points = 8.0 * coverage * edge_ratio * (1.0 if known and no_duplicates and unique.issubset(expected) else 0.0)
            self.initial_route_ratio = self.route_ratio(order, tasks) if is_valid else None
            self.active_plan_order = list(order) if is_valid else []
        self.publish_event({'event': 'PLAN_ACCEPTED' if is_valid else 'PLAN_INVALID',
                            'phase': 'DYNAMIC' if self.dynamic_sent else 'INITIAL',
                            'task_order': order, 'expected_pending': sorted(expected),
                            'coverage': round(coverage, 3), 'dependency_ratio': round(edge_ratio, 3),
                            'route_efficiency_ratio': round(self.dynamic_route_ratio if self.dynamic_sent and self.dynamic_route_ratio is not None else (self.initial_route_ratio or 0.0), 3)})
        self.publish_score()
        self.publish_visual_objective('PLAN_ACCEPTED' if is_valid else 'PLAN_INVALID')
        self.vlog('Validacao do plano: %s; razao de eficiencia=%s.' %
                  ('ACEITO' if is_valid else 'INVALIDO',
                   self.dynamic_route_ratio if self.dynamic_sent else self.initial_route_ratio))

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

    def current_objective_task(self):
        """Return the pending task currently represented by target_station/plan."""
        table = self.task_by_id()
        for candidate_id in self.active_plan_order:
            candidate = table.get(candidate_id)
            if candidate is None or candidate_id in self.completed:
                continue
            if not set(candidate.get('depends_on', [])).issubset(self.completed):
                continue
            if self.target_station is None or candidate['station'] == self.target_station:
                return candidate
        if self.target_station is not None:
            for candidate in self.current_tasks():
                if candidate['id'] in self.completed or candidate['station'] != self.target_station:
                    continue
                if set(candidate.get('depends_on', [])).issubset(self.completed):
                    return candidate
        return None

    def handle_complete(self, task_id):
        table = self.task_by_id()
        if task_id not in table:
            self.publish_event({'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': 'unknown_task'})
            return
        if task_id in self.completed:
            expected = self.current_objective_task()
            event = {
                'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': 'already_completed',
                'expected_task_id': expected['id'] if expected else None,
                'expected_task_type': expected['type'] if expected else None,
                'expected_station': expected['station'] if expected else self.target_station,
                'current_target': self.target_station,
            }
            if expected:
                self.log_warning(
                    'COMANDO complete REJEITADO: %s ja foi concluida. Objetivo atual: %s (%s) em %s. '
                    'Envie task_id=%s (ou CURRENT).' %
                    (task_id, expected['id'], expected['type'], expected['station'], expected['id']))
            else:
                self.log_warning('COMANDO complete REJEITADO: tarefa %s ja foi concluida.' % task_id)
            self.publish_event(event)
            return
        task = table[task_id]
        missing = [dep for dep in task['depends_on'] if dep not in self.completed]
        if missing:
            self.publish_event({'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': 'dependencies_not_completed', 'missing': missing})
            return
        if self.target_station != task['station'] or not self.arrived:
            expected = self.current_objective_task()
            reason = 'wrong_task_for_current_station' if self.target_station != task['station'] else 'robot_not_arrived'
            detail = {
                'event': 'TASK_REJECTED', 'task_id': task_id, 'reason': reason,
                'required_station': task['station'], 'current_target': self.target_station,
                'expected_task_id': expected['id'] if expected else None,
                'expected_task_type': expected['type'] if expected else None,
                'expected_station': expected['station'] if expected else self.target_station,
                'arrived': bool(self.arrived), 'robot_xy': list(self.robot_xy) if self.robot_xy else None,
            }
            if reason == 'wrong_task_for_current_station' and expected:
                self.log_warning(
                    'COMANDO complete REJEITADO: %s pertence a %s, mas o objetivo ativo e %s (%s) em %s. '
                    'Envie task_id=%s (ou CURRENT).' %
                    (task_id, task['station'], expected['id'], expected['type'], expected['station'], expected['id']))
            else:
                self.log_warning(
                    'COMANDO complete REJEITADO: tarefa=%s requer %s; objetivo=%s; chegada_confirmada=%s. '
                    'Aguarde ARRIVED em /challenge04/events.' %
                    (task_id, task['station'], self.target_station, self.arrived))
            self.publish_event(detail)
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
        # Retain the ARRIVED state only when the next task in the accepted order
        # is at this same station; otherwise move the visual objective to the
        # next planned station immediately.
        next_planned = None
        table = self.task_by_id()
        for next_id in self.active_plan_order:
            if next_id in self.completed or next_id not in table:
                continue
            candidate = table[next_id]
            if set(candidate.get('depends_on', [])).issubset(self.completed):
                next_planned = candidate
                break
        if not self.require_plan_submission:
            if next_planned is None:
                self.target_station = None
                self.arrived = False
            else:
                same_station = next_planned['station'] == task['station']
                self.target_station = next_planned['station']
                if not same_station:
                    self.arrived = False
        elif not next_planned or next_planned['station'] != task['station']:
            self.target_station = None
            self.arrived = False
        self.vlog('Tarefa %s validada (%s) na estacao %s; total=%d/%d.' %
                  (task_id, task['type'], task['station'], len(self.completed),
                   len(self.initial_tasks) + (len(self.dynamic_tasks) if self.dynamic_sent else 0)))
        self.publish_event({'event': 'TASK_COMPLETED', 'task_id': task_id, 'type': task['type'],
                            'station': task['station'], 'item': task['item']})
        self.publish_mission('TASK_COMPLETED')
        self.publish_score()
        self.publish_visual_objective('TASK_COMPLETED')
        next_objective = self.current_objective_task()
        if next_objective:
            self.vlog('Objetivo atualizado apos %s: proxima tarefa=%s tipo=%s estacao=%s.' %
                      (task_id, next_objective['id'], next_objective['type'], next_objective['station']))
        else:
            self.vlog('Tarefa %s concluida; nao ha outra tarefa liberada na sequencia atual.' % task_id)

    def trigger_dynamic_event(self):
        blocked_station = self.dynamic_blocked_station
        reroute = {task_id: station for task_id, station in self.dynamic_reroute.items()
                   if task_id not in self.completed}
        added_task_ids = [task['id'] for task in self.dynamic_tasks]
        message = str(self.dynamic_event_spec.get(
            'message', '%s interditada; redirecionar tarefas pendentes e incluir tarefas dinamicas.' % blocked_station))
        self.vlog('Evento dinamico: bloqueio de %s e atualizacao da missao.' % blocked_station)
        self.dynamic_sent = True
        self.mission_version = 2
        self.active_plan_order = []
        self.blocked_stations.add(blocked_station)
        if self.target_station == blocked_station:
            self.target_station = None
            self.arrived = False
        if not self.require_plan_submission:
            self.activate_automatic_plan('DYNAMIC', publish_event=True)
        self.publish_mission('DYNAMIC_UPDATE')
        self.publish_event({'event': 'DYNAMIC_CHANGE', 'blocked_station': blocked_station,
                            'rerouted_pending_tasks': reroute,
                            'added_tasks': added_task_ids,
                            'message': message})
        self.publish_score()
        self.publish_visual_objective('DYNAMIC_CHANGE')

    def tick(self):
        self.log_robot_state_status()
        if not self.started or self.finished:
            return
        if self.robot_xy is not None and self.target_station and not self.arrived:
            station = self.stations[self.target_station]
            dist = math.hypot(self.robot_xy[0] - station['x'], self.robot_xy[1] - station['y'])
            if dist <= self.arrival_tolerance:
                self.arrived = True
                self.vlog('Chegada confirmada em %s: pose=(%.3f, %.3f), distancia=%.3f m, tolerancia=%.3f m.' %
                          (self.target_station, self.robot_xy[0], self.robot_xy[1], dist, self.arrival_tolerance))
                self.publish_event({'event': 'ARRIVED', 'station': self.target_station, 'distance_m': round(dist, 3)})
                self.publish_visual_objective('ARRIVED')
        elapsed = self.elapsed()
        if self.dynamic_event_enabled and not self.dynamic_sent and elapsed >= self.dynamic_event_delay_sec:
            self.trigger_dynamic_event()
        if elapsed >= self.max_time_sec:
            self.finish('TIME_LIMIT')
        elif self.dynamic_event_enabled and self.dynamic_sent and len(self.completed) == len(self.initial_tasks) + len(self.dynamic_tasks):
            self.finish('COMPLETED')
        elif not self.dynamic_event_enabled and len(self.completed) == len(self.initial_tasks):
            self.finish('COMPLETED_INITIAL_MISSION')

    def calculate_score(self):
        task_count_for_execution = len(self.initial_tasks) + (len(self.dynamic_tasks) if self.dynamic_event_enabled else 0)
        task_execution = 8.0 * len(self.completed) / max(1, task_count_for_execution)
        planning = self.initial_plan_points if self.initial_plan_submitted else 0.0
        # 2 pontos para otimizacao do plano inicial e 3 para o plano refeito apos o evento.
        route_efficiency = 2.0 * (self.initial_route_ratio or 0.0) + 3.0 * (self.dynamic_route_ratio or 0.0)
        dynamic_replanning = 6.0 if (self.dynamic_event_enabled and self.dynamic_sent and self.dynamic_plan_valid and self.replan_acknowledged and not self.blocked_navigation_attempt) else 0.0
        time_efficiency = 3.0 * max(0.0, min(1.0, 1.0 - self.elapsed() / self.max_time_sec)) if self.max_time_sec > 0 else 0.0
        components = {
            'task_planning_and_dependency_validity': round(planning, 2),
            'route_sequence_efficiency': round(route_efficiency, 2),
            'operation_execution': round(task_execution, 2),
            'dynamic_replanning': round(dynamic_replanning, 2),
            'time_efficiency': round(time_efficiency, 2),
        }
        total = sum(components.values())
        maximum_score = 30.0 if self.dynamic_event_enabled else 21.0
        return {
            'challenge': '04', 'completed_tasks': sorted(self.completed),
            'scenario': copy.deepcopy(self.randomization_metadata),
            'mapping_mode': self.mapping_mode,
            'pending_tasks': sorted(set(t['id'] for t in self.current_tasks()) - self.completed),
            'elapsed_sec': round(self.elapsed(), 2), 'components': components,
            'total': round(min(maximum_score, total), 2), 'maximum': maximum_score,
            'initial_plan_valid': self.initial_plan_valid,
            'dynamic_plan_valid': self.dynamic_plan_valid,
            'replan_acknowledged': self.replan_acknowledged,
            'blocked_navigation_attempt': self.blocked_navigation_attempt,
            'finished': self.finished,
        }

    def publish_score(self):
        self.last_score = self.calculate_score()
        self._publish_json(self.score_pub, self.last_score)
        self.vlog('Pontuacao atual: %.2f/%.1f (componentes=%s).' %
                  (self.last_score['total'], self.last_score.get('maximum', 30.0), self.last_score['components']))

    def finish(self, reason):
        if self.finished:
            return
        self.finished = True
        score = self.calculate_score()
        score['finish_reason'] = reason
        self.last_score = score
        self._publish_json(self.score_pub, score)
        self.publish_event({'event': 'FINISHED', 'reason': reason, 'score': score})
        self.publish_visual_objective('FINISHED')
        self.log_info('Prova 04 finalizada: %s - %.2f/%.1f' %
                               (reason, score['total'], score.get('maximum', 30.0)))
        self.vlog('Resumo final: tarefas=%s; componentes=%s.' % (score['completed_tasks'], score['components']))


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
