"""Geometria do tabuleiro, registo do tabuleiro (FR-02, T-01) e referencial da ferramenta.

Convenções (``lite6_tictactoe/README.md`` e secção 1.1 do enunciado): o
referencial do tabuleiro tem origem no centro da grelha, na superfície de jogo,
``x`` a afastar-se do robô, ``y`` para a esquerda do robô, ``z`` para cima.
A casa (coluna i, linha j), contadas a partir de 0, fica em
``x = (j - 1) * 0.06``, ``y = (1 - i) * 0.06``.

Todas as poses produzidas aqui são poses do ``link_tcp`` (o ponto entre os
dedos da garra).  A cinemática dos LW1/LW2 trabalha com o ``link_eef`` (a
flange), por isso :func:`flange_from_tcp` retira o offset da ferramenta antes
da cinemática inversa.
"""

from dataclasses import dataclass
import argparse
import json

import numpy as np


FILES = 'abc'
RANKS = '123'
CELLS = tuple(f'{file_}{rank}' for rank in RANKS for file_ in FILES)
# Coordenadas no tabuleiro dos quatro cruzamentos interiores da grelha, reservados ao T-01.
GRID_CROSSINGS = {
    'a1/b2': (-0.030, 0.030), 'b1/c2': (-0.030, -0.030),
    'a2/b3': (0.030, 0.030), 'b2/c3': (0.030, -0.030),
}


def _unit(vector, name):
    vector = np.asarray(vector, dtype=float)
    norm = float(np.linalg.norm(vector))
    if norm < 1e-9:
        raise ValueError(f'{name} has zero length')
    return vector / norm


def tool_transform(offset):
    """Transformação do link_eef para um ponto ``offset`` metros ao longo do eixo z da ferramenta."""
    T = np.eye(4)
    T[2, 3] = float(offset)
    return T


def flange_from_tcp(T_tcp, tcp_offset):
    """Pose do link_eef que põe o link_tcp em ``T_tcp``."""
    return np.asarray(T_tcp, dtype=float) @ np.linalg.inv(tool_transform(tcp_offset))


def tcp_from_flange(T_eef, tcp_offset):
    return np.asarray(T_eef, dtype=float) @ tool_transform(tcp_offset)


@dataclass(frozen=True)
class BoardFrame:
    """Transformação rígida do referencial do tabuleiro para o ``link_base``."""

    T_base_board: np.ndarray

    @classmethod
    def from_three_points(cls, origin, x_point, y_point):
        """Referencial do tabuleiro a partir de três pontos tocados: centro, ponto em +x, ponto em +y.

        O Gram-Schmidt remove pequenos erros de medida; +z aponta para cima.
        """
        origin = np.asarray(origin, dtype=float).reshape(3)
        x_axis = _unit(np.asarray(x_point, dtype=float) - origin, 'x direction')
        y_raw = np.asarray(y_point, dtype=float) - origin
        y_axis = _unit(y_raw - np.dot(y_raw, x_axis) * x_axis, 'y direction')
        z_axis = _unit(np.cross(x_axis, y_axis), 'table normal')
        if z_axis[2] < 0.0:
            y_axis = -y_axis
            z_axis = -z_axis
        y_axis = np.cross(z_axis, x_axis)
        T = np.eye(4)
        T[:3, :3] = np.column_stack((x_axis, y_axis, z_axis))
        T[:3, 3] = origin
        return cls(T)

    @classmethod
    def from_correspondences(cls, board_points, base_points):
        """Ajuste rígido por mínimos quadrados (Kabsch) de N >= 3 pontos não colineares.

        ``board_points`` são as coordenadas conhecidas no referencial do
        tabuleiro (por exemplo as pontas exteriores das linhas da grelha),
        ``base_points`` os mesmos pontos tocados e medidos em link_base por
        cinemática direta.
        """
        P = np.asarray(board_points, dtype=float).reshape(-1, 3)
        Q = np.asarray(base_points, dtype=float).reshape(-1, 3)
        if len(P) < 3 or len(P) != len(Q):
            raise ValueError('need at least three matching reference points')
        p0, q0 = P.mean(axis=0), Q.mean(axis=0)
        if np.linalg.matrix_rank(P - p0, tol=1e-6) < 2:
            raise ValueError('reference points are collinear')
        H = (P - p0).T @ (Q - q0)
        U, _, Vt = np.linalg.svd(H)
        d = np.sign(np.linalg.det(Vt.T @ U.T)) or 1.0
        R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = q0 - R @ p0
        return cls(T)

    @classmethod
    def from_config(cls, frame_cfg):
        if 'reference_points' in frame_cfg:
            points = frame_cfg['reference_points']
            return cls.from_correspondences([p['board'] for p in points],
                                            [p['base'] for p in points])
        return cls.from_three_points(frame_cfg['origin'], frame_cfg['x_point'],
                                     frame_cfg['y_point'])

    def point(self, xyz_board):
        xyz_board = np.asarray(xyz_board, dtype=float).reshape(3)
        return self.T_base_board[:3, :3] @ xyz_board + self.T_base_board[:3, 3]

    def to_board(self, xyz_base):
        xyz_base = np.asarray(xyz_base, dtype=float).reshape(3)
        R = self.T_base_board[:3, :3]
        return R.T @ (xyz_base - self.T_base_board[:3, 3])

    def pose(self, xyz_board, yaw=0.0):
        """Pose com a ferramenta para baixo num ponto do tabuleiro; ``yaw`` em torno da vertical."""
        c, s = np.cos(yaw), np.sin(yaw)
        Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        T = np.eye(4)
        R_down_in_board = Rz @ np.diag([1.0, -1.0, -1.0])
        T[:3, :3] = self.T_base_board[:3, :3] @ R_down_in_board
        T[:3, 3] = self.point(xyz_board)
        return T


@dataclass(frozen=True)
class BoardLayout:
    frame: BoardFrame
    cell_size: float = 0.060
    supply_y: float = 0.140
    supply_pitch: float = 0.045
    supply_x_count: int = 5
    supply_o_count: int = 4

    @classmethod
    def from_config(cls, cfg):
        frame = BoardFrame.from_config(cfg['frames'][cfg['target']])
        board = cfg['board']
        return cls(frame=frame,
                   cell_size=float(board['cell_size']),
                   supply_y=float(board['supply_y']),
                   supply_pitch=float(board['supply_pitch']),
                   supply_x_count=int(board['supply_x_count']),
                   supply_o_count=int(board['supply_o_count']))

    @staticmethod
    def validate_cell(name):
        name = str(name).strip().lower()
        if len(name) != 2 or name[0] not in FILES or name[1] not in RANKS:
            raise ValueError(f'invalid cell {name!r}; expected a1 .. c3')
        return name

    def supply_names(self, mark=None):
        names = []
        if mark in (None, 'X', 'x'):
            names += [f'x{i}' for i in range(1, self.supply_x_count + 1)]
        if mark in (None, 'O', 'o'):
            names += [f'o{i}' for i in range(1, self.supply_o_count + 1)]
        return names

    def validate_supply(self, name):
        name = str(name).strip().lower()
        if len(name) < 2 or name[0] not in 'xo' or not name[1:].isdigit():
            raise ValueError(f'invalid supply name {name!r}')
        count = self.supply_x_count if name[0] == 'x' else self.supply_o_count
        if not 1 <= int(name[1:]) <= count:
            raise ValueError(f'{name!r} is outside {name[0]}1..{name[0]}{count}')
        return name

    def cell_xy(self, name):
        name = self.validate_cell(name)
        file_index = FILES.index(name[0])
        rank_index = RANKS.index(name[1])
        return np.array([(rank_index - 1) * self.cell_size,
                         (1 - file_index) * self.cell_size])

    def supply_xy(self, name):
        name = self.validate_supply(name)
        index = int(name[1:])
        count = self.supply_x_count if name[0] == 'x' else self.supply_o_count
        x = (index - 1 - (count - 1) / 2.0) * self.supply_pitch
        y = self.supply_y if name[0] == 'x' else -self.supply_y
        return np.array([x, y])

    def place_xy(self, place):
        place = str(place).strip().lower()
        return self.cell_xy(place) if place[:1] in FILES else self.supply_xy(place)

    def pose_for(self, place, height, yaw=0.0):
        """Pose do link_tcp, ferramenta para baixo, ``height`` metros acima de uma casa ou lugar da reserva."""
        xy = self.place_xy(place)
        return self.frame.pose([xy[0], xy[1], float(height)], yaw)

    def all_places(self):
        return list(CELLS) + self.supply_names()


def registration_errors(frame, measured, crossing_height=0.004):
    """T-01: distância entre os cruzamentos medidos e os previstos.

    ``measured`` associa o nome de um cruzamento (ver GRID_CROSSINGS), ou uma
    chave ``"x,y,z"`` em coordenadas do tabuleiro, a um ponto medido em
    link_base.  Os cruzamentos são tocados no topo das linhas da grelha,
    ``crossing_height`` acima da bancada (0.004 m no tabuleiro impresso, 0 no
    de papel).  Devolve ``[(nome, previsto, medido, erro_horizontal, erro)]``.
    """
    out = []
    for name, base_point in measured.items():
        if name in GRID_CROSSINGS:
            xy = GRID_CROSSINGS[name]
            board_point = [xy[0], xy[1], crossing_height]
        else:
            board_point = [float(v) for v in str(name).split(',')]
        predicted = frame.point(board_point)
        measured_point = np.asarray(base_point, dtype=float)
        diff = measured_point - predicted
        out.append((name, predicted, measured_point,
                    float(np.linalg.norm(diff[:2])), float(np.linalg.norm(diff))))
    return out


def main(argv=None):
    """Ajuda à calibração (FR-02, T-01).

    Sem argumentos: constrói o referencial do tabuleiro do alvo configurado,
    imprime-o e, se ``frames.<alvo>.check_points`` tiver cruzamentos tocados,
    imprime os erros do T-01.  Com ``--origin/--x-point/--y-point``: só imprime
    a transformação construída a partir desses três pontos.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default=None)
    parser.add_argument('--target', default=None)
    parser.add_argument('--origin', nargs=3, type=float)
    parser.add_argument('--x-point', nargs=3, type=float)
    parser.add_argument('--y-point', nargs=3, type=float)
    parser.add_argument('--tolerance', type=float, default=0.004)
    args = parser.parse_args(argv)
    if args.origin and args.x_point and args.y_point:
        frame = BoardFrame.from_three_points(args.origin, args.x_point, args.y_point)
        print(json.dumps(frame.T_base_board.tolist(), indent=2))
        return 0
    from .configuration import load_config
    cfg = load_config(args.config, args.target)
    frame_cfg = cfg['frames'][cfg['target']]
    frame = BoardFrame.from_config(frame_cfg)
    print(f'target {cfg["target"]}: T_base_board =')
    print(np.array2string(frame.T_base_board, precision=5, suppress_small=True))
    if 'reference_points' in frame_cfg:
        print('\nresiduals of the reference points (fit):')
        for p in frame_cfg['reference_points']:
            r = np.asarray(p['base']) - frame.point(p['board'])
            print(f'  board {p["board"]}: {np.linalg.norm(r) * 1000:.2f} mm')
    checks = frame_cfg.get('check_points') or {}
    if not checks:
        print('\nno check_points: touch the four grid crossings and add them '
              '(names a1/b2, b1/c2, a2/b3, b2/c3) to run T-01')
        return 0
    print(f'\nT-01 (acceptance < {args.tolerance * 1000:.1f} mm):')
    worst = 0.0
    for name, predicted, measured, horizontal, error in registration_errors(
            frame, checks, float(cfg['board'].get('grid_height', 0.004))):
        worst = max(worst, error)
        verdict = 'OK' if error < args.tolerance else 'FAIL'
        print(f'  {name:6s} predicted {np.round(predicted * 1000, 1)} mm, '
              f'measured {np.round(measured * 1000, 1)} mm, '
              f'error {error * 1000:.2f} mm (horizontal {horizontal * 1000:.2f}) {verdict}')
    print(f'  worst {worst * 1000:.2f} mm -> {"ACCEPTED" if worst < args.tolerance else "REJECTED"}')
    return 0 if worst < args.tolerance else 1


if __name__ == '__main__':
    raise SystemExit(main())
