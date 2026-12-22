"""T-01 / FR-02: mede um ponto tocado com as pontas dos dedos fechados (CD do LW1).

    ros2 run lite6_challenge touch --name a1/b2

Mover a garra fechada até as pontas tocarem no ponto (ponto de referência ou
cruzamento da grelha) e correr isto: lê o /joint_states, aplica a cinemática
direta do LW1 e o offset de toque da configuração, imprime o ponto em link_base
(e no referencial do tabuleiro, se o alvo estiver calibrado) e acrescenta-o a
``results/touch_points.csv``.  Fazer a média de algumas leituras por ponto.
"""

import argparse
import csv
from datetime import datetime, timezone
from pathlib import Path
import time

import numpy as np
import rclpy
from sensor_msgs.msg import JointState

from lite6_kinematics.forward_kinematics import forward_kinematics

from .board import BoardFrame, tcp_from_flange
from .configuration import load_config

ARM = [f'joint{i}' for i in range(1, 7)]


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--name', default='point')
    parser.add_argument('--config', default=None)
    parser.add_argument('--target', default=None)
    parser.add_argument('--samples', type=int, default=10)
    args, ros_args = parser.parse_known_args(argv)
    cfg = load_config(args.config, args.target, require_calibration=False)
    rclpy.init(args=ros_args)
    node = rclpy.create_node('lite6_challenge_touch')
    readings = []
    node.create_subscription(
        JointState, cfg['topics']['joint_states'],
        lambda m: readings.append(dict(zip(m.name, m.position))), 20)
    deadline = time.monotonic() + 10.0
    qs = []
    while len(qs) < args.samples and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        while readings:
            r = readings.pop(0)
            if all(j in r for j in ARM):
                qs.append([r[j] for j in ARM])
    node.destroy_node()
    rclpy.shutdown()
    if not qs:
        print('no /joint_states received')
        return 1
    q = np.mean(np.array(qs), axis=0)
    p = tcp_from_flange(forward_kinematics(q), float(cfg['tool']['touch_offset']))[:3, 3]
    print(f'{args.name}: link_base [{p[0]:.5f}, {p[1]:.5f}, {p[2]:.5f}] m '
          f'(mean of {len(qs)} readings)')
    frame_cfg = cfg['frames'][cfg['target']]
    if frame_cfg.get('calibrated', False):
        b = BoardFrame.from_config(frame_cfg).to_board(p)
        print(f'        board frame [{b[0]:.5f}, {b[1]:.5f}, {b[2]:.5f}] m')
    path = Path(cfg['logging']['directory']) / 'touch_points.csv'
    new = not path.exists()
    with path.open('a', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        if new:
            writer.writerow(['utc', 'name', 'x', 'y', 'z', *[f'q{i}' for i in range(1, 7)]])
        writer.writerow([datetime.now(timezone.utc).isoformat(), args.name,
                         *[f'{v:.6f}' for v in p], *[f'{v:.6f}' for v in q]])
    print(f'appended to {path}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
