"""Carrega e valida a configuração YAML do desafio.

Todos os valores que podem ser ajustados na sessão de validação (v_peak,
v_contact, alturas de preensão e de voo, ...) estão em ``config/challenge.yaml``;
o código não tem nenhuma dessas constantes (secção 8.2, regra 5).
"""

from pathlib import Path

import yaml


REQUIRED = {
    'tool': ('tcp_offset',),
    'board': ('cell_size', 'supply_y', 'supply_pitch', 'supply_x_count',
              'supply_o_count', 'grasp_height', 'flight_height', 'mark_height'),
    'motion': ('v_peak', 'v_contact', 'acceleration', 'final_approach', 'dt',
               'qdot_max', 'sigma_min', 'joint_tolerance', 'pose_tolerance',
               'segment_timeout', 'home'),
    'gripper': ('open', 'closed', 'duration', 'grasp_min', 'grasp_max'),
    'topics': ('joint_states', 'arm_action', 'gripper_action', 'stop', 'status',
               'command'),
    'game': ('robot_mark',),
    'logging': ('directory',),
}


def default_config_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('lite6_challenge')) / 'config' / 'challenge.yaml'
    except Exception:
        return Path(__file__).resolve().parents[1] / 'config' / 'challenge.yaml'


def validate(config, path='<config>'):
    for section, keys in REQUIRED.items():
        if section not in config:
            raise ValueError(f'{path}: missing section {section!r}')
        missing = [key for key in keys if key not in config[section]]
        if missing:
            raise ValueError(f'{path}: {section} is missing {", ".join(missing)}')
    m = config['motion']
    if not 0 < float(m['v_contact']) <= float(m['v_peak']):
        raise ValueError(f'{path}: need 0 < v_contact <= v_peak')
    b = config['board']
    if float(b['flight_height']) <= float(b['grasp_height']):
        raise ValueError(f'{path}: flight_height must be above grasp_height')
    if len(m['home']) != 6:
        raise ValueError(f'{path}: motion.home needs six joint angles')
    if str(config['game']['robot_mark']).upper() not in ('X', 'O'):
        raise ValueError(f'{path}: game.robot_mark must be X or O')
    return config


def load_config(path=None, target=None, require_calibration=True):
    path = Path(path) if path else default_config_path()
    with path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    selected = target or config.get('target', 'sim')
    if selected not in config.get('frames', {}):
        raise ValueError(f'unknown target {selected!r}')
    frame = config['frames'][selected]
    if require_calibration and not frame.get('calibrated', False):
        raise ValueError(
            f'target {selected!r} has no board registration; '
            f'fill frames.{selected} in {path} (see lite6_challenge touch)')
    config['target'] = selected
    config['_path'] = str(path)
    config.setdefault('session', {})
    return validate(config, path)


def flight_clearance(config):
    """Folga (m) entre a base de uma marca transportada e o topo das já colocadas.

    A marca fica com a base ``grasp_height`` abaixo do link_tcp (foi agarrada com
    o link_tcp a essa altura acima da superfície em que assentava).
    """
    b = config['board']
    return float(b['flight_height']) - float(b['grasp_height']) - float(b['mark_height'])
