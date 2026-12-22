"""Integração ROS 2 do Lite 6 para o desafio final do jogo do galo.

Reutiliza as labworks do grupo sem as copiar:
  LW0  sessão segura (session.py) e registo por jogada            FR-01, FR-08
  LW1  forward_kinematics (lite6_kinematics)                       FR-02, análise
  LW2  inverse_kinematics / select_solution (lite6_ik)             FR-03, FR-05 b
  LW3  jacobian / pose_error (lite6_velocity)                      FR-04, FR-07

Modos (parâmetro ``mode``):
  game                 jogar contra uma pessoa (por omissão)
  single               uma jogada P1, parâmetros ``supply`` e ``cell``
  repeat               T-04: ``repeat`` vezes a mesma jogada, ``next`` entre elas
  survey               T-02: IK e condicionamento de todos os lugares, sem movimento
  singularity_test     T-08 b: linha cartesiana em direção ao alinhamento do punho
  home                 só o FR-01: sessão segura e home

Comandos (stdin ou std_msgs/String em topics.command):
  b2 | O b2            jogada do adversário (a marca do adversário fica implícita)
  stop | resume        paragem do operador / reativação explícita (também topics.stop)
  board | new [X|O] | setup x=a1,b1 o=a2,b2 | empty x3 | retry | next | home | quit
"""

import csv
from datetime import datetime, timezone
import math
from pathlib import Path
import queue
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from lite6_kinematics.forward_kinematics import forward_kinematics
from lite6_velocity.velocity_control import pose_error

from .board import BoardLayout, tcp_from_flange
from .configuration import flight_clearance, load_config
from .game import Game, IllegalMove
from .planner import (PlanError, check_plan, line_samples, make_plan, sigma_min_of,
                      sigma_verdict, singularity_policy, survey, to_joint_space)
from .reserve import EmptyReserve, Reserve
from .trajectory import joint_move, joint_move_duration, straight_line


ARM_JOINTS = [f'joint{i}' for i in range(1, 7)]
FINGER_JOINT = 'finger_joint1'


class MotionError(RuntimeError):
    """Falha de manipulação (FR-07): abortar, recuar para home e reportar."""


class SafetyAbort(MotionError):
    pass


class OperatorStop(MotionError):
    pass


class GraspFailed(MotionError):
    pass


class MarkLost(MotionError):
    pass


class ControllerError(MotionError):
    def __init__(self, code, text):
        super().__init__(f'controller error_code={code} {text}'.strip())
        self.code = code


def now_utc():
    return datetime.now(timezone.utc).isoformat()


class ChallengeController(Node):
    def __init__(self):
        super().__init__('lite6_challenge')
        for name, default in (('config', ''), ('target', ''), ('mode', 'game'),
                              ('supply', 'x1'), ('cell', 'b2'), ('repeat', 10),
                              ('robot_mark', ''), ('stdin', True)):
            self.declare_parameter(name, default)
        config_path = str(self.get_parameter('config').value).strip() or None
        target = str(self.get_parameter('target').value).strip() or None
        self.cfg = load_config(config_path, target)
        self.layout = BoardLayout.from_config(self.cfg)
        self.tcp_offset = float(self.cfg['tool']['tcp_offset'])
        self.motion = self.cfg['motion']
        self.sigma_min, self.wrist_band = singularity_policy(self.motion)

        self.q = None
        self.q_velocity = None
        self.finger = None
        self.state_stamp = 0.0
        self.stopped = False
        self._stop_request = None          # definido pela thread que lê o stdin
        self.executor = None
        self.moving = False
        self.goal_handle = None
        self.commands = queue.Queue()
        self.move_id = 0
        self.segment = ''
        self._active_supply = ''
        self._active_cell = ''

        topics = self.cfg['topics']
        self.arm_client = ActionClient(self, FollowJointTrajectory, topics['arm_action'])
        self.gripper_client = ActionClient(self, FollowJointTrajectory,
                                           topics['gripper_action'])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, topics['status'], latched)
        self.create_subscription(JointState, topics['joint_states'], self._on_joint_state, 50)
        # QoS por omissão (volatile, reliable): compatível com o `ros2 topic pub`.
        self.create_subscription(Bool, topics['stop'], self._on_stop, 10)
        self.create_subscription(String, topics['command'], self._on_command, 10)

        log_dir = Path(self.cfg['logging']['directory'])
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.log_path = log_dir / f'challenge_{stamp}.csv'
        self.joint_log_path = log_dir / f'joints_{stamp}.csv'
        self._log_stream = self.log_path.open('w', newline='', encoding='utf-8')
        self._log_writer = csv.writer(self._log_stream)
        self._log_writer.writerow([
            'utc', 'move', 'event', 'supply', 'cell', 'status', 'detail', 'code',
            'sigma_min', 'qdot_max', 'position_error_m', 'q1', 'q2', 'q3', 'q4', 'q5', 'q6'])
        self._joint_stream = self.joint_log_path.open('w', newline='', encoding='utf-8')
        self._joint_writer = csv.writer(self._joint_stream)
        self._joint_writer.writerow(['t', 'move', 'segment', 'supply', 'cell',
                                     *ARM_JOINTS, FINGER_JOINT])
        self._joint_rows = 0
        self.write_log('session_start', status=self.cfg['target'],
                       detail=f'config={self.cfg["_path"]} v_peak={self.motion["v_peak"]} '
                              f'v_contact={self.motion["v_contact"]} '
                              f'grasp={self.cfg["board"]["grasp_height"]} '
                              f'flight={self.cfg["board"]["flight_height"]}')
        self.set_status('ready')

    # ------------------------------------------------------- entrada/saída
    def destroy_node(self):
        for stream in ('_log_stream', '_joint_stream'):
            if hasattr(self, stream) and not getattr(self, stream).closed:
                getattr(self, stream).close()
        return super().destroy_node()

    def _on_joint_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in ARM_JOINTS):
            self.q = np.array([positions[name] for name in ARM_JOINTS], dtype=float)
            velocities = dict(zip(msg.name, msg.velocity))
            if all(name in velocities for name in ARM_JOINTS):
                self.q_velocity = np.array([velocities[n] for n in ARM_JOINTS], dtype=float)
            stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            self.state_stamp = stamp if stamp > 0 else time.time()
        if FINGER_JOINT in positions:
            self.finger = float(positions[FINGER_JOINT])
        if self.moving and self.q is not None:
            self._joint_writer.writerow([
                f'{self.state_stamp:.4f}', self.move_id, self.segment,
                self._active_supply, self._active_cell,
                *[f'{v:.7f}' for v in self.q],
                '' if self.finger is None else f'{self.finger:.6f}'])
            self._joint_rows += 1
            if self._joint_rows % 50 == 0:
                self._joint_stream.flush()

    def _on_stop(self, msg):
        self.request_stop(bool(msg.data))

    def _on_command(self, msg):
        self.commands.put(('topic', str(msg.data)))

    def request_stop(self, stop):
        """FR-08: parar de imediato e ficar parado até ser explicitamente reativado."""
        if stop and not self.stopped:
            self.stopped = True
            self.halt()
            self.set_status('operator_stop')
            self.write_log('operator_stop', status='stopped')
        elif not stop and self.stopped:
            self.stopped = False
            self.set_status('reactivated')
            self.write_log('operator_resume', status='reactivated')

    def set_status(self, status):
        msg = String()
        msg.data = str(status)
        self.status_pub.publish(msg)
        self.get_logger().info(f'status: {status}')
        self.write_log('status', status=status)

    def announce(self, text):
        print(text, flush=True)
        self.write_log('announce', detail=text)

    def write_log(self, event, status='', detail='', code='', sigma='', qdot='', error=''):
        if not hasattr(self, '_log_writer'):
            return
        q = [''] * 6 if self.q is None else [f'{value:.8f}' for value in self.q]
        self._log_writer.writerow([
            now_utc(), self.move_id, event, self._active_supply, self._active_cell,
            status, detail, code, sigma, qdot, error, *q])
        self._log_stream.flush()

    # ------------------------------------------------------------- spin ROS
    def spin_for(self, seconds, allow_when_stopped=False):
        deadline = time.monotonic() + max(0.0, seconds)
        while rclpy.ok():
            self.executor.spin_once(timeout_sec=min(0.02, max(0.0, deadline - time.monotonic())))
            if self._stop_request is not None:
                request, self._stop_request = self._stop_request, None
                self.request_stop(request)
            if self.moving:
                self._refuse_moves_while_moving()
            if self.stopped and not allow_when_stopped:
                raise OperatorStop('operator stop is active')
            if time.monotonic() >= deadline:
                return

    def _refuse_moves_while_moving(self):
        """FR-06: uma jogada do adversário recebida com o robô em movimento está fora de vez."""
        kept = []
        while True:
            try:
                source, line = self.commands.get_nowait()
            except queue.Empty:
                break
            word = line.strip().lower().split()
            if word and word[0] in ('stop', 'resume'):
                self.request_stop(word[0] == 'stop')
            elif word and (len(word[-1]) == 2 and word[-1][0] in 'abcd'):
                self.announce(f'REFUSED {line.strip()!r}: not_your_turn (the robot is moving)')
                self.write_log('opponent_refused', status='not_your_turn', detail=line.strip())
            else:
                kept.append((source, line))
        for item in kept:
            self.commands.put(item)

    def wait_for_state(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and self.q is None and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.1)
        if self.q is None:
            raise MotionError('no complete arm state received on /joint_states')

    def wait_for_servers(self, timeout=15.0):
        for client, name in ((self.arm_client, 'arm'), (self.gripper_client, 'gripper')):
            deadline = time.monotonic() + timeout
            while not client.server_is_ready() and time.monotonic() < deadline:
                self.executor.spin_once(timeout_sec=0.1)
            if not client.server_is_ready():
                raise MotionError(f'{name} trajectory action server is not available')

    def _future(self, future, timeout, what):
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)
        if not future.done():
            raise MotionError(f'{what}: no answer within {timeout:.0f} s')
        return future.result()

    # -------------------------------------------------------------- commands
    @staticmethod
    def _point(values, seconds, velocities=None):
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in values]
        if velocities is not None:
            point.velocities = [float(v) for v in velocities]
        point.time_from_start = Duration(seconds=float(seconds)).to_msg()
        return point

    def _send_goal(self, client, names, points, what):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory()
        goal.trajectory.joint_names = names
        goal.trajectory.points = points
        handle = self._future(client.send_goal_async(goal), 5.0, f'{what}: send goal')
        if not handle.accepted:
            self.write_log(what, status='goal_rejected', code='rejected')
            raise ControllerError('rejected', f'{what}: goal rejected')
        return handle

    def halt(self):
        """Pára o braço onde está: substitui o objetivo atual por um "hold"."""
        if self.q is None:
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        goal.trajectory.points = [self._point(self.q, 0.1, [0.0] * 6)]
        self.arm_client.send_goal_async(goal)
        self.goal_handle = None
        self.write_log('halt', status='hold_sent')

    def tcp_position(self, q):
        return tcp_from_flange(forward_kinematics(q), self.tcp_offset)[:3, 3]

    def execute_joint_path(self, path, label, holding=False, sigma_rule=None,
                           final_pose=None):
        """Envia [(t, q)] como uma trajetória, monitoriza-a (FR-07, FR-08) e verifica o fim."""
        if self.stopped:
            raise OperatorStop('operator stop is active')
        sigma_min, wrist_band = sigma_rule or (self.sigma_min, self.wrist_band)
        qdot_limit = float(self.motion['qdot_max'])
        times = np.array([t for t, _ in path])
        qs = np.array([q for _, q in path])
        if len(path) < 2:
            return
        steps = np.abs(np.diff(qs, axis=0)) / np.maximum(np.diff(times)[:, None], 1e-6)
        planned_qdot = float(steps.max())
        # Abrandar um segmento inteiro mantém a sua geometria e a lei de
        # velocidade (só baixa velocidades) e garante o teto de velocidade de junta.
        scale = max(1.0, planned_qdot / qdot_limit)
        times = times * scale
        velocities = np.gradient(qs, times, axis=0)
        velocities[0] = velocities[-1] = 0.0
        points = [self._point(q, t, v) for t, q, v in zip(times[1:], qs[1:], velocities[1:])]
        self.segment = label
        self.set_status(label)
        self.write_log('segment_start', status=label,
                       detail=f'samples={len(points)} duration={times[-1]:.2f}s '
                              f'time_scale={scale:.3f}',
                       qdot=f'{planned_qdot / scale:.4f}')
        self.goal_handle = self._send_goal(self.arm_client, ARM_JOINTS, points, label)
        result_future = self.goal_handle.get_result_async()
        deadline = time.monotonic() + times[-1] + float(self.motion['segment_timeout'])
        worst_sigma = math.inf
        worst_qdot = 0.0
        grasp_min = float(self.cfg['gripper']['grasp_min'])
        while not result_future.done():
            try:
                self.spin_for(0.02)
            except OperatorStop:
                raise
            sigma = sigma_min_of(self.q)
            worst_sigma = min(worst_sigma, sigma)
            if sigma_verdict(self.q, sigma, sigma_min, wrist_band) == 'abort':
                self.halt()
                raise SafetyAbort(f'{label}: measured sigma_min {sigma:.5f} < {sigma_min:.5f}')
            if self.q_velocity is not None:
                worst_qdot = max(worst_qdot, float(np.max(np.abs(self.q_velocity))))
                if worst_qdot > 1.2 * qdot_limit:
                    self.halt()
                    raise SafetyAbort(f'{label}: measured joint speed {worst_qdot:.3f} rad/s')
            if holding and self.finger is not None and self.finger < grasp_min:
                self.halt()
                raise MarkLost(f'{label}: mark lost (finger_joint1={self.finger * 1000:.2f} mm)')
            if time.monotonic() > deadline:
                self.halt()
                raise MotionError(f'{label}: the controller did not finish in time')
        result = result_future.result()
        code = result.result.error_code
        self.goal_handle = None
        if code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.write_log(label, status='controller_error', code=code,
                           detail=result.result.error_string)
            raise ControllerError(code, f'{label}: {result.result.error_string}')
        # Deixar chegar o último /joint_states e depois verificar o alvo.
        settle = time.monotonic() + 1.0
        q_target = qs[-1]
        while True:
            self.spin_for(0.05)
            q_error = float(np.max(np.abs(self.q - q_target)))
            if q_error <= float(self.motion['joint_tolerance']) or time.monotonic() > settle:
                break
        pose_err = ''
        if final_pose is not None:
            T_now = tcp_from_flange(forward_kinematics(self.q), self.tcp_offset)
            pose_err_m = float(np.linalg.norm(pose_error(T_now, final_pose)[:3]))
            pose_err = f'{pose_err_m:.6f}'
            if pose_err_m > float(self.motion['pose_tolerance']):
                raise MotionError(f'{label}: TCP {pose_err_m * 1000:.1f} mm from the target')
        if q_error > float(self.motion['joint_tolerance']):
            raise MotionError(f'{label}: joint error {math.degrees(q_error):.2f} deg at the end')
        self.write_log(label, status='reached', code=code, sigma=f'{worst_sigma:.6f}',
                       qdot=f'{worst_qdot:.4f}', error=pose_err)

    def move_joints(self, q_target, label, holding=False):
        q_target = np.asarray(q_target, dtype=float)
        duration = joint_move_duration(
            self.q, q_target, self.tcp_position, float(self.motion['v_peak']),
            float(self.motion['qdot_max']),
            float(self.motion.get('joint_move_min_duration', 1.0)))
        path = joint_move(self.q, q_target, duration, float(self.motion['dt']))
        self.execute_joint_path(path, label, holding)

    def move_line(self, start, end, label, final=False, holding=False, sigma_rule=None,
                  plan_rule=None):
        samples = line_samples(start, end, self.motion, final)
        sigma_min, wrist_band = plan_rule or sigma_rule or (self.sigma_min, self.wrist_band)
        try:
            path = to_joint_space(samples, self.q, self.tcp_offset, sigma_min,
                                  float(self.motion.get('max_ik_step', 0.2)), label,
                                  wrist_band)
        except PlanError as error:
            raise SafetyAbort(str(error)) from error
        self.execute_joint_path([(s.time, q) for s, q, _ in path], label, holding,
                                sigma_rule, final_pose=end)

    def command_gripper(self, closed, verify=False):
        grip = self.cfg['gripper']
        position = float(grip['closed'] if closed else grip['open'])
        label = 'closing_gripper' if closed else 'opening_gripper'
        self.segment = label
        self.set_status(label)
        handle = self._send_goal(self.gripper_client, [FINGER_JOINT],
                                 [self._point([position], float(grip['duration']))], label)
        result = self._future(handle.get_result_async(), float(grip['duration']) + 5.0, label)
        code = result.result.error_code
        # Fechados sobre uma marca, os dedos param e o objetivo pode reportar um
        # erro de tolerância: quem decide é a posição do finger_joint1 (README).
        self.spin_for(0.3)
        self.write_log(label, status='done', code=code,
                       detail='' if self.finger is None else f'finger={self.finger:.5f}')
        if verify:
            if self.finger is None:
                raise GraspFailed('grasp cannot be verified: finger_joint1 is absent')
            lower, upper = float(grip['grasp_min']), float(grip['grasp_max'])
            if not lower <= self.finger <= upper:
                raise GraspFailed(f'grasp failed: finger_joint1={self.finger * 1000:.2f} mm, '
                                  f'expected {lower * 1000:.1f}..{upper * 1000:.1f} mm')
            self.write_log('grasp', status='verified', detail=f'finger={self.finger:.5f}')

    # ------------------------------------------------------------------ P1
    def plan_move(self, supply, cell):
        """Verificação prévia do FR-05 b: lança PlanError (reportado, sem movimento)."""
        board = self.cfg['board']
        plan = make_plan(self.layout, supply, cell, float(board['grasp_height']),
                         float(board['flight_height']),
                         float(board.get('wait_height', board['flight_height'])))
        return check_plan(plan, np.asarray(self.motion['home'], dtype=float), self.cfg)

    def execute_pick_place(self, supply, cell, command=''):
        """Primitiva P1 (FR-03).  Devolve a duração em tempo de relógio."""
        self.wait_for_state()
        self.move_id += 1
        self._active_supply, self._active_cell = supply, cell
        started = time.monotonic()
        self.write_log('move_command', status='received', detail=command or f'{supply}->{cell}')
        try:
            plan = self.plan_move(supply, cell)
        except PlanError as error:
            self.set_status('refused')
            self.write_log('refused', status='refused', detail=str(error))
            raise
        self.write_log('preflight', status='ok',
                       detail=f'sigma_min={plan.report["sigma_min"]:.5f} at '
                              f'{plan.report["sigma_where"]}; joint margin '
                              f'{math.degrees(plan.report["margin"]):.1f} deg at '
                              f'{plan.report["margin_where"]}')
        for label, q in plan.selected.items():
            self.write_log('selected_configuration', status=label,
                           detail=' '.join(f'{v:.5f}' for v in q))
        self.moving = True
        try:
            home = np.asarray(self.motion['home'], dtype=float)
            if float(np.max(np.abs(self.q - home))) > float(self.motion['joint_tolerance']):
                self.move_joints(home, 'moving_home')
            self.command_gripper(False)
            self.move_joints(plan.selected['supply_wait'], 'moving_to_waiting_pose')
            self.move_line(plan.supply_wait, plan.supply_contact, 'descending_to_mark',
                           final=True)
            self.command_gripper(True, verify=True)
            self.move_line(plan.supply_contact, plan.supply_flight, 'lifting_mark',
                           holding=True)
            self.move_line(plan.supply_flight, plan.cell_flight, 'transit_to_cell',
                           holding=True)
            self.move_line(plan.cell_flight, plan.cell_contact, 'placing_mark',
                           final=True, holding=True)
            self.command_gripper(False)
            self.move_line(plan.cell_contact, plan.cell_flight, 'leaving_cell')
            self.move_joints(home, 'returning_home')
            self.segment = 'home'
            elapsed = time.monotonic() - started
            self.set_status('move_done')
            self.write_log('move_end', status='done', detail=f'cycle={elapsed:.2f}s',
                           error=f'{float(np.max(np.abs(self.q - home))):.6f}')
            return elapsed
        finally:
            self.moving = False

    def recover(self, error):
        """FR-07: reportar, recuar na vertical até à altura de voo e depois ir para home."""
        t0 = time.monotonic()
        kind = type(error).__name__
        self.moving = True              # continuar a registar as juntas enquanto parado
        self.segment = 'stopped' if self.stopped else 'abort'
        self.set_status('aborted')
        self.write_log('abort', status=kind, detail=str(error))
        self.announce(f'ABORT ({kind}): {error}')
        if self.stopped:
            self.announce('Operator stop active: send "resume" (or false on the stop topic) '
                          'to reactivate; the arm then returns home.')
            while rclpy.ok() and self.stopped:
                self.spin_for(0.1, allow_when_stopped=True)
            t0 = time.monotonic()
        self.wait_for_state()
        self.segment = 'recovery'
        try:
            T_now = tcp_from_flange(forward_kinematics(self.q), self.tcp_offset)
            board_z = self.layout.frame.to_board(T_now[:3, 3])[2]
            flight = float(self.cfg['board']['flight_height'])
            if board_z < flight - 0.002:
                T_up = np.array(T_now, copy=True)
                T_up[:3, 3] = self.layout.frame.point(
                    [*self.layout.frame.to_board(T_now[:3, 3])[:2], flight])
                try:
                    self.move_line(T_now, T_up, 'recovery_retreat')
                except MotionError as retreat_error:
                    self.write_log('recovery_retreat', status='failed', detail=str(retreat_error))
            if isinstance(error, (MarkLost, GraspFailed)):
                try:
                    self.command_gripper(False)
                except MotionError:
                    pass
            self.move_joints(self.motion['home'], 'safe_home')
            elapsed = time.monotonic() - t0
            self.set_status('recovered_home')
            self.write_log('recovered', status='home', detail=f'recovery={elapsed:.2f}s')
            self.announce(f'Back home in {elapsed:.1f} s.')
        except MotionError as home_error:
            self.get_logger().error(f'could not return home: {home_error}')
            self.write_log('recovered', status='failed', detail=str(home_error))
        finally:
            self.moving = False
            self.segment = ''

    def go_home_at_start(self):
        """FR-01: sessão segura (braço real) e home no arranque."""
        if self.cfg['session'].get('enabled', False):
            from .session import open_safe_session
            open_safe_session(self.cfg, lambda e, s, c: self.write_log(e, status=s, code=c))
        self.moving = True
        self.segment = 'startup_home'
        try:
            self.move_joints(self.motion['home'], 'startup_home')
        finally:
            self.moving = False
        self.write_log('home', status='startup', detail=' '.join(f'{v:.5f}' for v in self.q))
        self.set_status('home')

    # -------------------------------------------------------------- commands
    def next_command(self, prompt=''):
        if prompt:
            print(prompt, flush=True)
        while rclpy.ok():
            try:
                return self.commands.get_nowait()[1]
            except queue.Empty:
                self.spin_for(0.05, allow_when_stopped=True)
        raise KeyboardInterrupt


def _stdin_reader(controller):
    for line in sys.stdin:
        word = line.strip().lower()
        if word in ('stop', 'resume'):
            controller._stop_request = word == 'stop'
        else:
            controller.commands.put(('stdin', line))
    controller.commands.put(('stdin', 'quit'))


def _parse_setup(words):
    x_cells, o_cells = [], []
    for word in words:
        key, _, cells = word.partition('=')
        target = x_cells if key.lower() == 'x' else o_cells if key.lower() == 'o' else None
        if target is None:
            raise ValueError('setup: use x=a1,b1 o=a2')
        target += [c for c in cells.split(',') if c]
    return Game.from_position(x_cells, o_cells)


def _play_game(c):
    robot = (str(c.get_parameter('robot_mark').value).strip()
             or str(c.cfg['game']['robot_mark'])).upper()
    reserve = Reserve(c.layout.supply_names(), c.cfg['game'].get('supply_occupied'))
    game = Game()
    waiting_retry = False

    def show():
        c.announce(f'\n{game.text()}\nrobot={robot}  to move={game.to_move}  '
                   f'reserve: {reserve.text()}')

    show()
    while rclpy.ok():
        outcome = game.announce(robot)
        if outcome is None and game.to_move == robot and not waiting_retry:
            cell = game.choose_robot_move(robot)
            try:
                supply = reserve.next(robot)
            except EmptyReserve as error:
                c.set_status('reserve_empty')
                c.write_log('refused', status='reserve_empty', detail=str(error))
                c.announce(f'REFUSED: {error} (no motion). Refill and use "setup"/"new".')
                waiting_retry = True
                continue
            c.announce(f'Robot: {supply} -> {cell}')
            try:
                elapsed = c.execute_pick_place(supply, cell, f'robot {robot} {cell}')
                reserve.take(supply)
                game.play(cell, robot)
                c.announce(f'Robot move done in {elapsed:.1f} s.')
                show()
            except PlanError as error:
                c.announce(f'REFUSED {cell} from {supply}: {error.reason} (no motion)')
                waiting_retry = True
            except MotionError as error:
                if isinstance(error, GraspFailed):
                    reserve.mark_empty(supply)
                c.recover(error)
                c.announce('Use "retry" to try again (the robot keeps its turn).')
                waiting_retry = True
            continue
        if outcome is not None:
            text = {'robot_wins': 'VICTORY: the robot wins',
                    'robot_loses': 'DEFEAT: the opponent wins',
                    'draw': 'DRAW'}[outcome]
            c.set_status(f'game_{outcome}')
            c.announce(f'Game over: {text}.  ("new" for another game)')
        line = c.next_command(f'Opponent ({"O" if robot == "X" else "X"}): '
                              'cell (a1..c3) or command')
        words = line.strip().split()
        if not words:
            continue
        head = words[0].lower()
        try:
            if head == 'quit':
                return
            if head == 'board':
                show()
            elif head == 'retry':
                waiting_retry = False
            elif head == 'home':
                c.moving = True
                try:
                    c.move_joints(c.motion['home'], 'operator_home')
                finally:
                    c.moving = False
            elif head == 'new':
                if len(words) > 1:
                    robot = words[1].upper()
                # O operador repõe as marcas: a reserva volta a começar cheia.
                reserve = Reserve(c.layout.supply_names(), c.cfg['game'].get('supply_occupied'))
                game, waiting_retry = Game(), False
                show()
            elif head == 'setup':
                game, waiting_retry = _parse_setup(words[1:]), False
                show()
            elif head == 'empty':
                for name in words[1:]:
                    reserve.mark_empty(c.layout.validate_supply(name))
                show()
            else:
                human = 'O' if robot == 'X' else 'X'
                mark, cell = (words[0], words[1]) if len(words) > 1 else (human, words[0])
                if mark.upper() == robot:
                    raise IllegalMove('not_your_turn', f'{robot} is the robot\'s mark')
                game.play(cell, mark)
                c.write_log('opponent_move', status='accepted', detail=line.strip())
                c.announce(f'Opponent {mark.upper()} {cell.lower()}: accepted')
                show()
        except IllegalMove as error:
            c.write_log('opponent_refused', status=error.reason, detail=line.strip())
            c.set_status(f'illegal_{error.reason}')
            c.announce(f'REFUSED {line.strip()!r}: {error.reason}: {error} (no motion)')
        except (ValueError, MotionError) as error:
            if isinstance(error, MotionError):
                c.recover(error)
            else:
                c.announce(f'REFUSED {line.strip()!r}: {error}')


def _run_survey(c):
    rows = survey(c.layout, c.cfg, np.asarray(c.motion['home'], dtype=float))
    path = Path(c.cfg['logging']['directory']) / f'T02_survey_{datetime.now():%Y%m%d_%H%M%S}.csv'
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['place', 'height', 'height_m', 'status', 'reason', 'sigma_min',
                         'manipulability', 'manipulability_ratio', 'joint_margin_deg',
                         *[f'q{i}_deg' for i in range(1, 7)]])
        for r in rows:
            q = [''] * 6 if r['q'] is None else [f'{math.degrees(v):.2f}' for v in r['q']]
            writer.writerow([r['place'], r['height_name'], r['height_m'], r['status'],
                             r['reason'], f'{r["sigma_min"]:.5f}', f'{r["manipulability"]:.6f}',
                             f'{r["manipulability_ratio"]:.4f}', f'{r["margin_deg"]:.1f}', *q])
    worst = min((r for r in rows if r['q'] is not None), key=lambda r: r['manipulability_ratio'])
    c.announce(f'T-02: {sum(r["status"] == "ok" for r in rows)}/{len(rows)} poses resolved; '
               f'minimum manipulability {worst["manipulability_ratio"]:.3f} of the best, '
               f'at {worst["place"]} {worst["height_name"]}; CSV {path}')


def _singularity_test(c):
    """T-08 b: uma linha vertical do TCP em direção ao alinhamento do punho; espera-se um aborto."""
    test = c.cfg['singularity_test']
    start = c.layout.frame.pose([0, 0, 0])
    T_start, T_end = np.array(start), np.array(start)
    T_start[:3, 3], T_end[:3, 3] = test['start'], test['end']
    rule = (float(test['sigma_abort']), 0.0)
    from .planner import solve
    q_start = solve(T_start, c.q, c.tcp_offset, 'singularity_test start')
    c.moving = True
    try:
        c.move_joints(q_start, 'singularity_test_start')
        # O plano não é verificado contra o limiar (plan_rule): a linha é enviada
        # tal como comandada e tem de ser o monitor em execução a pará-la (T-08 b).
        c.move_line(T_start, T_end, 'singularity_test', sigma_rule=rule,
                    plan_rule=(0.0, 0.0))
        c.announce('T-08 b: the line ended WITHOUT an abort (check the configured line)')
    except SafetyAbort as error:
        c.announce(f'T-08 b: aborted as expected: {error}')
        c.moving = False
        c.recover(error)
    finally:
        c.moving = False


def main(args=None):
    rclpy.init(args=args)
    controller = None
    executor = SingleThreadedExecutor()
    try:
        controller = ChallengeController()
        controller.executor = executor
        executor.add_node(controller)
        mode = str(controller.get_parameter('mode').value).strip().lower()
        if mode == 'survey':
            _run_survey(controller)
            return
        if bool(controller.get_parameter('stdin').value):
            threading.Thread(target=_stdin_reader, args=(controller,), daemon=True).start()
        controller.wait_for_state()
        controller.wait_for_servers()
        try:
            controller.go_home_at_start()
        except MotionError as error:
            controller.recover(error)
            raise
        supply = str(controller.get_parameter('supply').value).strip().lower()
        cell = str(controller.get_parameter('cell').value).strip().lower()
        if mode == 'home':
            controller.announce('Home reached.')
        elif mode == 'single':
            try:
                elapsed = controller.execute_pick_place(supply, cell)
                controller.announce(f'{supply} -> {cell} done in {elapsed:.1f} s')
            except PlanError as error:
                controller.announce(f'REFUSED: {error} (no motion)')
            except MotionError as error:
                controller.recover(error)
        elif mode == 'repeat':
            count = int(controller.get_parameter('repeat').value)
            for k in range(1, count + 1):
                try:
                    elapsed = controller.execute_pick_place(supply, cell, f'repeat {k}/{count}')
                    controller.announce(f'repetition {k}/{count} done in {elapsed:.1f} s')
                except MotionError as error:
                    controller.recover(error)
                if k < count:
                    while controller.next_command(
                            f'Put the mark back on {supply} and send "next"').strip() != 'next':
                        pass
        elif mode == 'singularity_test':
            _singularity_test(controller)
        else:
            _play_game(controller)
    except (KeyboardInterrupt, EOFError):
        if controller is not None:
            controller.get_logger().warning('operator interrupted the program')
            controller.halt()
    except Exception as error:
        if controller is not None:
            controller.get_logger().error(str(error))
            controller.write_log('fatal', detail=str(error))
        else:
            raise
    finally:
        if controller is not None:
            controller.set_status('shutdown')
            executor.remove_node(controller)
            controller.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
