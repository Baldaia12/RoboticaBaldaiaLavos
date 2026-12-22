"""FR-01 no braço real: a sessão segura do LW0, antes de qualquer movimento.

Mesma sequência e verificações do ``safe_session`` do LW0 do grupo (lw0/parte2/
lite6/session.py): ler o TCP e verificar que está dentro da fronteira, limpar
avisos e erros, definir as velocidades reduzidas das juntas e do TCP e a
fronteira do TCP, ligar a fronteira e o modo reduzido, ativar o movimento e pôr
o estado pronto.  Cada código de retorno do SDK é registado e qualquer código
diferente de zero pára o programa antes de haver movimento.

O modo fica a cargo do driver ros2_control (``lab real``), que comanda o braço
em modo servo; as trajetórias são enviadas pelo ros2_control, como no
simulador.  No Gazebo não há controlador UFACTORY, por isso ``session.enabled``
é false e só se faz o movimento para home do FR-01.
"""


class SessionError(RuntimeError):
    pass


def _code(value):
    if isinstance(value, (list, tuple)):
        return value[0] if value else -1
    return value


def open_safe_session(cfg, log):
    """Corre a sequência do LW0.  ``log(event, status, code)`` regista cada chamada."""
    session = cfg.get('session', {})
    try:
        from xarm.wrapper import XArmAPI
    except ImportError as error:
        raise SessionError('xArm-Python-SDK is not installed (pip install xarm-python-sdk)') from error
    arm = XArmAPI(str(session['ip']), is_radian=False)
    try:
        if not arm.connected:
            raise SessionError(f'no connection to the controller at {session["ip"]}')

        def check(value, what):
            code = _code(value)
            log('session', what, code)
            if code != 0:
                raise SessionError(f'{what} failed (code={value})')

        boundary = [int(v) for v in session['tcp_boundary']]
        code, pose = arm.get_position(is_radian=False)
        check(code, 'get_position')
        x, y, z = pose[:3]
        xmax, xmin, ymax, ymin, zmax, zmin = boundary
        if not (xmin <= x <= xmax and ymin <= y <= ymax and zmin <= z <= zmax):
            raise SessionError(f'TCP outside the boundary: x={x:.1f} y={y:.1f} z={z:.1f} mm')
        check(arm.clean_warn(), 'clean_warn')
        check(arm.clean_error(), 'clean_error')
        check(arm.set_reduced_max_joint_speed(float(session['reduced_max_joint_speed'])),
              'set_reduced_max_joint_speed')
        check(arm.set_reduced_max_tcp_speed(float(session['reduced_max_tcp_speed'])),
              'set_reduced_max_tcp_speed')
        check(arm.set_reduced_tcp_boundary(boundary), 'set_reduced_tcp_boundary')
        check(arm.set_fence_mode(True), 'set_fence_mode')
        check(arm.set_reduced_mode(True), 'set_reduced_mode')
        check(arm.motion_enable(enable=True), 'motion_enable')
        check(arm.set_state(0), 'set_state(0)')
        log('session', f'ready mode={arm.mode} state={arm.state} err={arm.error_code}', 0)
    finally:
        arm.disconnect()
