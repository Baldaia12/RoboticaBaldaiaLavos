"""Geração de trajetórias do desafio (tópico 7 do programa: escalamento temporal).

Produzem-se dois tipos de movimento, ambos como referências densas com tempo,
que a cinemática inversa do LW2 converte para o espaço das juntas:

* ``straight_line`` / ``final_approach``: translação retilínea do TCP com a
  orientação mantida, temporizada por um perfil de velocidade trapezoidal (ou
  triangular) com velocidades inicial e final dadas.  ``final_approach``
  implementa a lei de velocidade da secção 3.2 do enunciado: a partir do
  repouso, até ``v_peak`` em trânsito, descida monotónica até ``v_contact`` e
  nunca mais do que ``v_contact`` nos últimos ``approach_distance`` antes do
  contacto.
* ``joint_move``: movimento no espaço das juntas com escalamento temporal de
  quinto grau (jerk mínimo), usado entre home e a pose de espera.
  ``joint_move_duration`` escolhe a menor duração para a qual a velocidade do
  TCP (cinemática direta do LW1) fica abaixo de ``v_peak`` e todas as
  velocidades de junta abaixo de ``qdot_max``.

Os perfis são analíticos e amostrados no tempo, pelo que a velocidade guardada
em cada amostra é a velocidade exata da referência nesse instante.
"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class CartesianSample:
    time: float
    T: np.ndarray
    twist: np.ndarray
    speed: float


@dataclass(frozen=True)
class SpeedProfile:
    """Perfil de velocidade trapezoidal ao longo de uma distância, com velocidades extremas dadas."""

    length: float
    v_start: float
    v_end: float
    v_cruise: float
    acceleration: float

    @classmethod
    def plan(cls, length, v_start, v_end, v_peak, acceleration):
        length = max(0.0, float(length))
        a = max(float(acceleration), 1e-9)
        v_peak = max(float(v_peak), 1e-9)
        v_start = min(max(0.0, float(v_start)), v_peak)
        v_end = min(max(0.0, float(v_end)), v_peak)
        # Um segmento demasiado curto para passar de v_start a v_end fica com a
        # exigência mais forte: nunca exceder a velocidade final (lado do contacto).
        if abs(v_start ** 2 - v_end ** 2) > 2 * a * length:
            v_low = min(v_start, v_end)
            return cls(length, v_low, v_low, v_low, a)
        v_top = math.sqrt(a * length + 0.5 * (v_start ** 2 + v_end ** 2))
        v_cruise = max(min(v_peak, v_top), v_start, v_end)
        return cls(length, v_start, v_end, v_cruise, a)

    @property
    def d_acc(self):
        return (self.v_cruise ** 2 - self.v_start ** 2) / (2 * self.acceleration)

    @property
    def d_dec(self):
        return (self.v_cruise ** 2 - self.v_end ** 2) / (2 * self.acceleration)

    @property
    def t_acc(self):
        return (self.v_cruise - self.v_start) / self.acceleration

    @property
    def t_dec(self):
        return (self.v_cruise - self.v_end) / self.acceleration

    @property
    def t_cruise(self):
        d = max(0.0, self.length - self.d_acc - self.d_dec)
        return d / self.v_cruise if self.v_cruise > 0 else 0.0

    @property
    def duration(self):
        if self.length <= 0.0:
            return 0.0
        return self.t_acc + self.t_cruise + self.t_dec

    def at(self, t):
        """(distância, velocidade) no instante ``t``."""
        t = min(max(float(t), 0.0), self.duration)
        a = self.acceleration
        if t <= self.t_acc:
            return self.v_start * t + 0.5 * a * t * t, self.v_start + a * t
        if t <= self.t_acc + self.t_cruise:
            return self.d_acc + self.v_cruise * (t - self.t_acc), self.v_cruise
        tau = t - self.t_acc - self.t_cruise
        s = (self.length - self.d_dec) + self.v_cruise * tau - 0.5 * a * tau * tau
        return min(s, self.length), max(self.v_cruise - a * tau, self.v_end)


def speed_at_distance(s, length, v_start, v_end, v_peak, acceleration):
    """Envelope de velocidade à distância ``s`` de uma linha (usado pelos testes)."""
    if length <= 0.0:
        return 0.0
    s = min(max(float(s), 0.0), length)
    a = max(float(acceleration), 1e-9)
    from_start = math.sqrt(max(0.0, v_start * v_start + 2.0 * a * s))
    from_end = math.sqrt(max(0.0, v_end * v_end + 2.0 * a * (length - s)))
    return min(float(v_peak), from_start, from_end)


def _time_grid(duration, dt):
    if duration <= 0.0:
        return [0.0]
    n = max(1, int(math.ceil(duration / float(dt) - 1e-9)))
    return [duration * k / n for k in range(n + 1)]


def straight_line(T_start, T_end, dt, v_start, v_end, v_peak, acceleration,
                  t_offset=0.0):
    """Amostra uma translação retilínea do TCP mantendo a orientação final."""
    T_start = np.asarray(T_start, dtype=float)
    T_end = np.asarray(T_end, dtype=float)
    delta = T_end[:3, 3] - T_start[:3, 3]
    length = float(np.linalg.norm(delta))
    direction = delta / length if length > 1e-12 else np.zeros(3)
    profile = SpeedProfile.plan(length, v_start, v_end, v_peak, acceleration)
    result = []
    for t in _time_grid(profile.duration, dt):
        distance, speed = profile.at(t)
        T = np.array(T_end, copy=True)
        T[:3, 3] = T_start[:3, 3] + direction * distance
        twist = np.zeros(6)
        twist[:3] = direction * speed
        result.append(CartesianSample(t_offset + t, T, twist, speed))
    last = result[-1]
    result[-1] = CartesianSample(last.time, np.array(T_end, copy=True),
                                 last.twist, last.speed)
    return result


def final_approach(T_start, T_end, approach_distance, dt,
                   v_peak, v_contact, acceleration, v_start=0.0, guard=0.0):
    """Uma linha cujos últimos ``approach_distance`` nunca excedem ``v_contact``.

    A primeira parte acelera até no máximo ``v_peak`` e desacelera até
    exatamente ``v_contact`` onde começa o segmento final; o segmento final é
    percorrido a ``v_contact`` e o braço pára no contacto.  Acrescentam-se
    ``guard`` metros antes do segmento final para que o atraso de seguimento do
    controlador não leve velocidade de trânsito para dentro dele.
    """
    approach_distance = float(approach_distance) + max(0.0, float(guard))
    T_start = np.asarray(T_start, dtype=float)
    T_end = np.asarray(T_end, dtype=float)
    delta = T_end[:3, 3] - T_start[:3, 3]
    length = float(np.linalg.norm(delta))
    if length <= approach_distance + 1e-12:
        return straight_line(T_start, T_end, dt, min(v_start, v_contact), 0.0,
                             v_contact, acceleration)
    direction = delta / length
    T_boundary = np.array(T_end, copy=True)
    T_boundary[:3, 3] = T_end[:3, 3] - direction * approach_distance
    fast = straight_line(T_start, T_boundary, dt, v_start, v_contact,
                         v_peak, acceleration)
    slow = straight_line(T_boundary, T_end, dt, v_contact, 0.0,
                         v_contact, acceleration, t_offset=fast[-1].time)
    return fast[:-1] + slow


def minimum_jerk(tau):
    """Escalamento temporal de quinto grau: s(tau) e ds/dtau, tau em [0, 1]."""
    tau = min(max(float(tau), 0.0), 1.0)
    s = 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
    ds = 30 * tau ** 2 - 60 * tau ** 3 + 30 * tau ** 4
    return s, ds


def joint_move(q_start, q_end, duration, dt):
    """Amostras [(t, q)] de um movimento de jerk mínimo no espaço das juntas."""
    q_start = np.asarray(q_start, dtype=float)
    q_end = np.asarray(q_end, dtype=float)
    out = []
    for t in _time_grid(duration, dt):
        s, _ = minimum_jerk(t / duration if duration > 0 else 1.0)
        out.append((t, q_start + s * (q_end - q_start)))
    out[-1] = (out[-1][0], np.array(q_end, copy=True))
    return out


def joint_move_duration(q_start, q_end, tcp_position, v_peak, qdot_max,
                        minimum=0.5, samples=60):
    """Menor duração de jerk mínimo com velocidade do TCP <= v_peak e |qdot| <= qdot_max.

    ``tcp_position(q)`` devolve a posição do TCP de um vetor de juntas (CD do LW1).
    Para um movimento de duração D, qdot = delta * s'(tau) / D e a velocidade do
    TCP é |dp/ds| * s'(tau) / D, por isso D é a maior das duas exigências.
    """
    q_start = np.asarray(q_start, dtype=float)
    delta = np.asarray(q_end, dtype=float) - q_start
    peak_ds = 1.875                         # máximo de s'(tau), em tau = 0.5
    joint_time = peak_ds * float(np.max(np.abs(delta))) / max(qdot_max, 1e-9)
    tcp_time = 0.0
    previous = np.asarray(tcp_position(q_start), dtype=float)
    s_previous = 0.0
    for k in range(1, samples + 1):
        tau = k / samples
        s, _ = minimum_jerk(tau)
        _, ds_mid = minimum_jerk((k - 0.5) / samples)
        current = np.asarray(tcp_position(q_start + s * delta), dtype=float)
        if s - s_previous > 1e-12:
            dp_ds = float(np.linalg.norm(current - previous)) / (s - s_previous)
            tcp_time = max(tcp_time, dp_ds * ds_mid / max(v_peak, 1e-9))
        previous, s_previous = current, s
    return max(float(minimum), joint_time, tcp_time * 1.02)
