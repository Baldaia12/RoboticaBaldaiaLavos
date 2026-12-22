"""Planeamento da primitiva P1, acessibilidade e condicionamento (FR-03, FR-05 b, FR-07).

Um plano guarda as poses do link_tcp da primitiva P1 (secção 3.1 do enunciado)
e os segmentos entre elas.  Antes de qualquer movimento, ``check_plan`` corre a
cinemática inversa do LW2 em todas as poses críticas e nas amostras densas de
todos os segmentos cartesianos, e recusa a jogada (com motivo) se uma pose for
inacessível, violar uma gama de junta, mudar de configuração do braço/punho a
meio (o que varre as marcas vizinhas, PR-05) ou se aproximar de uma
singularidade mais do que a margem configurada (Jacobiano do LW3).
"""

from dataclasses import dataclass, field
import math

import numpy as np

from lite6_ik.inverse_kinematics import JOINT_LIMITS, inverse_kinematics, select_solution
from lite6_velocity.velocity_control import jacobian

from .board import flange_from_tcp
from .trajectory import final_approach, straight_line


class PlanError(RuntimeError):
    """Jogada recusada antes do movimento; ``reason`` diz porquê."""

    def __init__(self, reason, where=''):
        super().__init__(f'{where}: {reason}' if where else reason)
        self.reason = reason
        self.where = where


def sigma_min_of(q):
    """Menor valor singular do Jacobiano do LW3."""
    return float(np.linalg.svd(jacobian(q), compute_uv=False).min())


def manipulability(q):
    """Manipulabilidade de Yoshikawa sqrt(det(J J^T)) = produto dos valores singulares."""
    return float(np.prod(np.linalg.svd(jacobian(q), compute_uv=False)))


def joint_limit_margin(q):
    """Menor distância (rad) de qualquer junta ao limite da sua gama."""
    q = np.asarray(q, dtype=float)
    return float(np.min(np.minimum(q - JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1] - q)))


def solve(T_tcp, q_reference, tcp_offset, where=''):
    """IK do LW2 de uma pose do link_tcp: a solução mais próxima de ``q_reference``."""
    solutions = inverse_kinematics(flange_from_tcp(T_tcp, tcp_offset))
    if not solutions:
        raise PlanError('unreachable pose (no inverse kinematic solution)', where)
    q = select_solution(solutions, q_reference)
    if q is None:
        raise PlanError('every inverse kinematic solution violates a joint range', where)
    return q


@dataclass
class Segment:
    label: str
    kind: str                 # 'joint' (juntas) ou 'line' (linha)
    start: object             # pose (linha) ou None (juntas: a partir do q atual)
    end: object               # pose (linha) ou vetor de juntas (juntas)
    final: bool = False       # termina em contacto: aplica-se a lei de velocidade
    holding: bool = False     # há uma marca na garra
    v_end: float = 0.0


@dataclass
class PickPlacePlan:
    supply: str
    cell: str
    supply_wait: np.ndarray
    supply_contact: np.ndarray
    supply_flight: np.ndarray
    cell_flight: np.ndarray
    cell_contact: np.ndarray
    selected: dict = field(default_factory=dict)
    report: dict = field(default_factory=dict)

    def poses(self):
        return (
            ('supply_wait', self.supply_wait),
            ('supply_contact', self.supply_contact),
            ('supply_flight', self.supply_flight),
            ('cell_flight', self.cell_flight),
            ('cell_contact', self.cell_contact),
        )

    def cartesian_segments(self):
        """(nome, início, fim, final, com_marca) dos cinco segmentos cartesianos da P1."""
        return (
            ('descending_to_mark', self.supply_wait, self.supply_contact, True, False),
            ('lifting_mark', self.supply_contact, self.supply_flight, False, True),
            ('transit_to_cell', self.supply_flight, self.cell_flight, False, True),
            ('placing_mark', self.cell_flight, self.cell_contact, True, True),
            ('leaving_cell', self.cell_contact, self.cell_flight, False, False),
        )


def make_plan(layout, supply, cell, grasp_height, flight_height, wait_height=None,
              yaw=0.0):
    wait_height = flight_height if wait_height is None else wait_height
    supply = layout.validate_supply(supply)
    return PickPlacePlan(
        supply=supply,
        cell=layout.validate_cell(cell),
        supply_wait=layout.pose_for(supply, wait_height, yaw),
        supply_contact=layout.pose_for(supply, grasp_height, yaw),
        supply_flight=layout.pose_for(supply, flight_height, yaw),
        cell_flight=layout.pose_for(cell, flight_height, yaw),
        cell_contact=layout.pose_for(cell, grasp_height, yaw),
    )


def line_samples(start, end, motion, final=False):
    """A referência cartesiana de um segmento, com a lei de velocidade do 3.2."""
    kwargs = dict(dt=float(motion['dt']), v_peak=float(motion['v_peak']),
                  acceleration=float(motion['acceleration']))
    if final:
        return final_approach(start, end, float(motion['final_approach']),
                              v_contact=float(motion['v_contact']),
                              guard=float(motion.get('approach_guard', 0.0)), **kwargs)
    return straight_line(start, end, v_start=0.0, v_end=0.0, **kwargs)


def is_wrist_pass(q, wrist_band):
    """True perto do alinhamento do punho q5 = 0 (eixos das juntas 4 e 6 alinhados)."""
    return abs(math.remainder(float(q[4]), 2 * math.pi)) < wrist_band


def singularity_policy(motion):
    """(sigma_min, wrist_band) da configuração; wrist_band 0 desliga a passagem pelo punho."""
    band = (math.radians(float(motion.get('wrist_band_deg', 0.0)))
            if motion.get('wrist_pass', False) else 0.0)
    return float(motion['sigma_min']), band


def sigma_verdict(q, sigma, sigma_min, wrist_band):
    """'ok', 'wrist_pass' (tolerado, ver README) ou 'abort'."""
    if sigma >= sigma_min:
        return 'ok'
    if wrist_band > 0.0 and is_wrist_pass(q, wrist_band):
        return 'wrist_pass'
    return 'abort'


def to_joint_space(samples, q_start, tcp_offset, sigma_min, max_step, where='',
                   wrist_band=0.0):
    """IK densa de uma referência cartesiana: [(amostra, q, sigma)].

    Lança PlanError se uma amostra for inacessível, estiver demasiado perto de
    uma singularidade ou se a solução escolhida saltar (uma mudança de
    configuração entre duas amostras seguidas maior do que ``max_step`` rad).

    Com a ferramenta vertical, o Lite 6 encontra o alinhamento do punho q5 = 0
    num anel que atravessa o tabuleiro (enunciado, PR-07).  Uma linha vertical
    que o atravessa não precisa de movimento na direção perdida (não há rotação
    comandada, q4 e q6 ficam constantes), por isso a IK analítica mantém-se
    contínua e as velocidades de junta limitadas.  Com ``wrist_band`` > 0, uma
    amostra abaixo de ``sigma_min`` só é tolerada se |q5| < wrist_band E o
    passo de junta ficar abaixo de ``max_step``; qualquer outra amostra com
    sigma baixo recusa a jogada.
    """
    q_previous = np.asarray(q_start, dtype=float)
    out = []
    for sample in samples:
        q = solve(sample.T, q_previous, tcp_offset, where)
        step = float(np.max(np.abs(q - q_previous)))
        if out and step > max_step:
            raise PlanError(
                f'configuration change of {math.degrees(step):.1f} deg between two '
                f'samples (limit {math.degrees(max_step):.1f} deg)', where)
        sigma = sigma_min_of(q)
        if sigma_verdict(q, sigma, sigma_min, wrist_band) == 'abort':
            raise PlanError(
                f'too close to a singularity (sigma_min={sigma:.5f} < {sigma_min:.5f}) '
                f'at z={sample.T[2, 3]:.3f} m', where)
        out.append((sample, q, sigma))
        q_previous = q
    return out


def check_plan(plan, q_home, cfg):
    """Verificação prévia de uma jogada inteira.  Devolve ``plan`` com ``selected`` e ``report``.

    Lança PlanError com o motivo (FR-05 b), sem qualquer movimento.
    """
    motion = cfg['motion']
    tcp_offset = float(cfg['tool']['tcp_offset'])
    sigma_min, wrist_band = singularity_policy(motion)
    max_step = float(motion.get('max_ik_step', 0.35))
    margin_min = math.radians(float(motion.get('joint_limit_margin_deg', 0.0)))
    q = np.asarray(q_home, dtype=float)
    selected = {}
    worst = {'sigma_min': math.inf, 'sigma_where': '', 'margin': math.inf,
             'margin_where': ''}

    def note(q_value, where, sigma):
        if sigma < worst['sigma_min']:
            worst['sigma_min'], worst['sigma_where'] = sigma, where
        margin = joint_limit_margin(q_value)
        if margin < worst['margin']:
            worst['margin'], worst['margin_where'] = margin, where
        if margin < margin_min:
            raise PlanError(
                f'joint range margin {math.degrees(margin):.1f} deg < '
                f'{math.degrees(margin_min):.1f} deg', where)

    for label, pose in plan.poses():
        where = f'{label} ({plan.supply if label.startswith("supply") else plan.cell})'
        q = solve(pose, q, tcp_offset, where)
        sigma = sigma_min_of(q)
        if sigma_verdict(q, sigma, sigma_min, wrist_band) == 'abort':
            raise PlanError(
                f'too close to a singularity (sigma_min={sigma:.5f} < {sigma_min:.5f})', where)
        note(q, where, sigma)
        selected[label] = q

    q = selected['supply_wait']
    joint_paths = {}
    for label, start, end, final, _ in plan.cartesian_segments():
        path = to_joint_space(line_samples(start, end, motion, final), q, tcp_offset,
                              sigma_min, max_step, label, wrist_band)
        for sample, q_sample, sigma in path:
            note(q_sample, label, sigma)
        joint_paths[label] = path
        q = path[-1][1]
    plan.selected = selected
    plan.report = dict(worst, joint_paths=joint_paths)
    return plan


def survey(layout, cfg, q_reference):
    """T-02: IK, gamas de junta e condicionamento de todas as casas e lugares das reservas.

    Devolve um dict por (lugar, altura) com a solução escolhida ou o motivo da
    recusa.
    """
    board = cfg['board']
    heights = (('grasp', float(board['grasp_height'])),
               ('flight', float(board['flight_height'])),
               ('wait', float(board.get('wait_height', board['flight_height']))))
    tcp_offset = float(cfg['tool']['tcp_offset'])
    sigma_limit, wrist_band = singularity_policy(cfg['motion'])
    rows = []
    for place in layout.all_places():
        for name, height in heights:
            row = {'place': place, 'height_name': name, 'height_m': height}
            try:
                q = solve(layout.pose_for(place, height), q_reference, tcp_offset, place)
                sv = np.linalg.svd(jacobian(q), compute_uv=False)
                verdict = sigma_verdict(q, float(sv.min()), sigma_limit, wrist_band)
                row.update(q=q, sigma_min=float(sv.min()), manipulability=float(np.prod(sv)),
                           margin_deg=math.degrees(joint_limit_margin(q)),
                           status='refused' if verdict == 'abort' else 'ok',
                           reason={'ok': '', 'wrist_pass': 'wrist alignment (tolerated)',
                                   'abort': 'near singularity'}[verdict])
            except PlanError as error:
                row.update(q=None, sigma_min=float('nan'), manipulability=float('nan'),
                           margin_deg=float('nan'), status='refused', reason=error.reason)
            rows.append(row)
    best = max((r['manipulability'] for r in rows if r['q'] is not None), default=1.0)
    for r in rows:
        r['manipulability_ratio'] = r['manipulability'] / best if r['q'] is not None else float('nan')
    return rows
