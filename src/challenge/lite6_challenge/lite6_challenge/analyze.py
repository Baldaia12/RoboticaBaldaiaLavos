"""Métricas do T-03, T-05 e T-06 a partir dos ângulos de junta registados (sem ROS).

    ros2 run lite6_challenge analyze results/joints_AAAAmmdd_HHMMSS.csv [--config ...]

Para cada jogada registada pelo ``play`` (uma linha por amostra de /joint_states):

* T-05 / PR-04 (lei de velocidade): a velocidade do TCP é reconstruída a partir
  dos ângulos registados e do Jacobiano do LW3, v_tcp = v_eef + w x (R_eef * [0 0 d]).
  Para cada aproximação que termina em contacto (``descending_to_mark``,
  ``placing_mark``) indica o pico em trânsito e a velocidade máxima nos últimos
  ``final_approach`` metros.  Aceitação: final <= 1.2 v_contact (alvo 1.05),
  pico >= 0.8 v_peak (alvo 0.95).
* T-03 / PR-03 (retilinidade e verticalidade): durante as descidas finais e as
  subidas, a maior distância horizontal do TCP à vertical do ponto de preensão
  ou de pousar e a maior inclinação do eixo da ferramenta.
* T-03 / PR-05 (folga de voo): a menor altura da base da marca transportada
  acima do topo das marcas no tabuleiro, durante o trânsito.
* T-06 / PR-06: os ângulos de junta em home depois de cada jogada e a sua dispersão.

Imprime um resumo e escreve ``<entrada>_metrics.csv``.
"""

import argparse
import csv
from collections import OrderedDict
import math
from pathlib import Path

import numpy as np

from lite6_kinematics.forward_kinematics import forward_kinematics
from lite6_velocity.velocity_control import jacobian

from .board import BoardFrame
from .configuration import load_config

ARM = [f'joint{i}' for i in range(1, 7)]
CONTACT_SEGMENTS = ('descending_to_mark', 'placing_mark')
VERTICAL_SEGMENTS = ('descending_to_mark', 'lifting_mark', 'placing_mark', 'leaving_cell')


def read_joint_log(path):
    rows = list(csv.DictReader(open(path, encoding='utf-8')))
    moves = OrderedDict()
    for r in rows:
        moves.setdefault(int(r['move']), []).append(r)
    return moves


def joint_rates(times, qs, window=0.02):
    """Velocidades de junta das amostras registadas.

    No simulador o /joint_states chega a ~1 kHz e os seus carimbos temporais
    oscilam: algumas amostras repetem o carimbo anterior ou chegam atrasadas (o
    np.gradient divide então por zero, ou transforma um erro de 1 ms num pico de
    velocidade).  Cada velocidade é o declive de uma reta de mínimos quadrados
    q(t) sobre as amostras dentro de ``window`` segundos, pelo que um carimbo
    errado quase não a altera.
    """
    qs = np.asarray(qs, dtype=float)
    t = np.asarray(times, dtype=float)
    n = len(t)
    if n < 3:
        return np.zeros_like(qs)
    order = np.argsort(t, kind='stable')
    t, q = t[order] - t[order][0], qs[order]
    zero = np.zeros((1,))
    S_t = np.concatenate([zero, np.cumsum(t)])
    S_tt = np.concatenate([zero, np.cumsum(t * t)])
    S_q = np.vstack([np.zeros((1, q.shape[1])), np.cumsum(q, axis=0)])
    S_tq = np.vstack([np.zeros((1, q.shape[1])), np.cumsum(t[:, None] * q, axis=0)])
    lo = np.searchsorted(t, t - window / 2, side='left')
    hi = np.searchsorted(t, t + window / 2, side='right')
    k = (hi - lo).astype(float)
    st, stt = S_t[hi] - S_t[lo], S_tt[hi] - S_tt[lo]
    sq, stq = S_q[hi] - S_q[lo], S_tq[hi] - S_tq[lo]
    var = k * stt - st * st
    rate = np.zeros_like(q)
    ok = var > 1e-12
    rate[ok] = (k[ok, None] * stq[ok] - st[ok, None] * sq[ok]) / var[ok, None]
    out = np.empty_like(rate)
    out[order] = rate
    return out


def tcp_kinematics(times, qs, tcp_offset):
    """Posições do TCP, eixos da ferramenta e velocidades (Jacobiano) das amostras registadas."""
    qs = np.asarray(qs, dtype=float)
    qdot = joint_rates(times, qs)
    positions, axes, speeds = [], [], []
    for q, qd in zip(qs, qdot):
        T = forward_kinematics(q)
        r = T[:3, :3] @ np.array([0.0, 0.0, tcp_offset])
        twist = jacobian(q) @ qd
        v = twist[:3] + np.cross(twist[3:], r)
        positions.append(T[:3, 3] + r)
        axes.append(T[:3, 2])
        speeds.append(float(np.linalg.norm(v)))
    return np.array(positions), np.array(axes), np.array(speeds), qdot


def segment_slices(rows):
    out = OrderedDict()
    for i, r in enumerate(rows):
        out.setdefault(r['segment'], []).append(i)
    return out


def analyse_move(rows, cfg, frame):
    tcp_offset = float(cfg['tool']['tcp_offset'])
    m, b = cfg['motion'], cfg['board']
    t = np.array([float(r['t']) for r in rows])
    qs = np.array([[float(r[j]) for j in ARM] for r in rows])
    p, z_axis, speed, qdot = tcp_kinematics(t, qs, tcp_offset)
    board_p = np.array([frame.to_board(x) for x in p])
    up = frame.T_base_board[:3, 2]
    out = {'move': rows[0]['move'], 'supply': rows[0]['supply'], 'cell': rows[0]['cell'],
           'qdot_max': float(np.max(np.abs(qdot))) if len(qdot) else 0.0}
    v_peak, v_contact = float(m['v_peak']), float(m['v_contact'])
    final_d = float(m['final_approach'])
    for name, idx in segment_slices(rows).items():
        idx = np.array(idx)
        if name in CONTACT_SEGMENTS:
            end = board_p[idx[-1]]
            dist_to_end = np.linalg.norm(board_p[idx] - end, axis=1)
            final = speed[idx][dist_to_end <= final_d + 1e-4]
            transit = speed[idx][dist_to_end > final_d + 1e-4]
            out[f'{name}_peak'] = float(transit.max()) if len(transit) else 0.0
            out[f'{name}_final_max'] = float(final.max()) if len(final) else 0.0
            out[f'{name}_peak_ratio'] = out[f'{name}_peak'] / v_peak
            out[f'{name}_final_ratio'] = out[f'{name}_final_max'] / v_contact
        if name in VERTICAL_SEGMENTS:
            anchor = board_p[idx[-1]] if name in CONTACT_SEGMENTS else board_p[idx[0]]
            horizontal = np.linalg.norm(board_p[idx, :2] - anchor[:2], axis=1)
            tilt = np.degrees(np.arccos(np.clip(-(z_axis[idx] @ up), -1.0, 1.0)))
            out[f'{name}_horizontal_mm'] = float(horizontal.max() * 1000)
            out[f'{name}_tilt_deg'] = float(tilt.max())
        if name == 'transit_to_cell':
            bottom = board_p[idx, 2] - float(b['grasp_height'])
            out['clearance_mm'] = float((bottom.min() - float(b['mark_height'])) * 1000)
        if name in ('moving_to_waiting_pose', 'transit_to_cell', 'returning_home'):
            out[f'{name}_peak'] = float(speed[idx].max())
    homes = [i for i, r in enumerate(rows) if r['segment'] == 'returning_home']
    if homes:
        out['home_q_deg'] = np.degrees(qs[homes[-1]])
        out['duration_s'] = float(t[-1] - t[0])
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('joint_log')
    parser.add_argument('--config', default=None)
    parser.add_argument('--target', default=None)
    args = parser.parse_args(argv)
    cfg = load_config(args.config, args.target)
    frame = BoardFrame.from_config(cfg['frames'][cfg['target']])
    m = cfg['motion']
    results = []
    for move, rows in read_joint_log(args.joint_log).items():
        if move == 0 or not any(r['segment'] in CONTACT_SEGMENTS for r in rows):
            continue
        results.append(analyse_move(rows, cfg, frame))
    if not results:
        print('no P1 moves in this log')
        return 1
    print(f'{len(results)} moves; v_peak={m["v_peak"]} m/s, v_contact={m["v_contact"]} m/s, '
          f'final_approach={m["final_approach"]} m\n')
    print(f'{"move":>4} {"supply":>6} {"cell":>4} | {"peak/vp":>7} {"fin/vc":>6} '
          f'{"peak/vp":>7} {"fin/vc":>6} | {"horiz":>5} {"tilt":>5} | {"clear":>6} {"qdot":>5}')
    print(f'{"":>17}| {"grasp approach":^14} {"place approach":^14} | {"PR-03 mm/deg":^11} |'
          f' {"PR-05 mm":>6}')
    keys = OrderedDict()
    for r in results:
        horiz = max(r.get(f'{s}_horizontal_mm', 0) for s in VERTICAL_SEGMENTS)
        tilt = max(r.get(f'{s}_tilt_deg', 0) for s in VERTICAL_SEGMENTS)
        r['horizontal_mm'], r['tilt_deg'] = horiz, tilt
        print(f'{r["move"]:>4} {r["supply"]:>6} {r["cell"]:>4} | '
              f'{r.get("descending_to_mark_peak_ratio", 0):7.2f} '
              f'{r.get("descending_to_mark_final_ratio", 0):6.2f} '
              f'{r.get("placing_mark_peak_ratio", 0):7.2f} '
              f'{r.get("placing_mark_final_ratio", 0):6.2f} | {horiz:5.2f} {tilt:5.2f} | '
              f'{r.get("clearance_mm", float("nan")):6.1f} {r["qdot_max"]:5.2f}')
        keys.update((k, None) for k in r if k != 'home_q_deg')
    final = [r.get(f'{s}_final_ratio', 0) for r in results for s in CONTACT_SEGMENTS]
    peak = [r.get(f'{s}_peak_ratio', 0) for r in results for s in CONTACT_SEGMENTS]
    print(f'\nPR-04: worst final/v_contact = {max(final):.3f} (<= 1.20, target 1.05); '
          f'lowest peak/v_peak = {min(peak):.3f} (>= 0.80, target 0.95)')
    print(f'PR-03: max horizontal {max(r["horizontal_mm"] for r in results):.2f} mm '
          f'(< 3, target 1); max tilt {max(r["tilt_deg"] for r in results):.2f} deg (< 3, target 1)')
    clear = [r['clearance_mm'] for r in results if 'clearance_mm' in r]
    if clear:
        print(f'PR-05: min flight clearance {min(clear):.1f} mm (>= 10, target 20)')
    homes = np.array([r['home_q_deg'] for r in results if 'home_q_deg' in r])
    if len(homes):
        spread = homes.max(axis=0) - homes.min(axis=0)
        print('T-06: home spread per joint (deg) = '
              + ' '.join(f'{v:.3f}' for v in spread) + ' (< 0.5)')
    out = Path(args.joint_log).with_name(Path(args.joint_log).stem + '_metrics.csv')
    with out.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(keys), extrasaction='ignore')
        writer.writeheader()
        for r in results:
            writer.writerow({k: (f'{v:.5f}' if isinstance(v, float) else v)
                             for k, v in r.items()})
    print(f'\nmetrics written to {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
