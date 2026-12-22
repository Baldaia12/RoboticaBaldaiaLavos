# Challenge — Jogo do Galo

Esta pasta é simultaneamente a fonte executável e a pasta de entrega do Desafio Final.

O pacote ROS 2 `lite6_challenge` integra o código das LW0–LW3 (sem o copiar) com o tabuleiro e
as marcas do pacote `lite6_tictactoe`:

| Labwork | Reutilizado em | Para |
|---|---|---|
| LW0 | `session.py` (sequência do `safe_session`), registo por jogada | FR-01, FR-08 |
| LW1 | `lite6_kinematics.forward_kinematics` | FR-02, T-01 (`touch`), análise dos registos |
| LW2 | `lite6_ik.inverse_kinematics` / `select_solution` | FR-03, FR-05 b |
| LW3 | `lite6_velocity.jacobian` / `pose_error` | FR-04, FR-07, T-05 |

## Estrutura

- `lite6_challenge/`: pacote ROS 2 do grupo (`config/challenge.yaml` tem todos os parâmetros).
- `results/`: registos (`challenge_*.csv` eventos, `joints_*.csv` ângulos a ~50 Hz) e métricas.
- `videos/`, `report/`: evidências e relatório.

## Compilação

```bash
cd ~/dev_ws
colcon build --symlink-install --packages-select lite6_challenge
source ~/dev_ws/install/setup.bash
```

## Como correr (simulador: `lab sim` noutro terminal)

```bash
ros2 run lite6_challenge play                                   # jogo (robô X, começa)
ros2 run lite6_challenge play --ros-args -p robot_mark:=O       # robô O
ros2 run lite6_challenge play --ros-args -p mode:=single -p supply:=x1 -p cell:=b2
ros2 run lite6_challenge play --ros-args -p mode:=repeat -p supply:=x1 -p cell:=b2 -p repeat:=10   # T-04
ros2 run lite6_challenge play --ros-args -p mode:=survey        # T-02, sem movimento
ros2 run lite6_challenge play --ros-args -p mode:=singularity_test   # T-08 b
ros2 run lite6_challenge analyze results/joints_<data>.csv      # T-03, T-05, T-06
ros2 run lite6_challenge touch --name a1/b2                     # T-01: mede um ponto tocado
ros2 run lite6_challenge check_board                            # T-01: erros dos cruzamentos
```

Robô real: `lab real <ip>`, `target: real` (ou `-p target:=real`), registo do tabuleiro em
`frames.real` e `session.enabled: true` para abrir a sessão segura do LW0 (FR-01).

### Interface do adversário (FR-06)

Escreve-se no terminal do `play` ou publica-se em `/lite6_challenge/command` (`std_msgs/String`):

| Comando | Efeito |
|---|---|
| `b2` ou `O b2` | jogada do adversário (validada: casa existe, vazia, vez certa, jogo em curso) |
| `stop` / `resume` | paragem do operador / reativação explícita (FR-08) |
| `setup x=a1,b1 o=a2,b2` | posição de partida (T-07 b) |
| `empty x3 x4` | lugares da reserva deixados vazios à mão (T-07 c) |
| `new [X\|O]`, `retry`, `board`, `home`, `quit` | novo jogo, repetir jogada após falha, mostrar, home, sair |

Uma jogada recebida enquanto o robô se move é recusada como fora de vez. A paragem também se dá com
`ros2 topic pub --once /lite6_challenge/stop std_msgs/Bool "{data: true}"` (e `false` para reativar).

## Decisões de conceção (para o relatório)

- **TCP.** As alturas de `challenge.yaml` são do `link_tcp` (entre os dedos), que fica 83.6 mm além
  do `link_eef` usado pela cinemática dos LW1–LW3. O planeador converte cada pose antes da IK
  (`board.flange_from_tcp`). Sem isto a garra descia 66.6 mm para dentro da mesa, que era a causa
  das falhas `descending_to_mark: Cartesian target was not reached` dos registos de 21/12.
- **Lei de velocidade (FR-04).** Perfis trapezoidais analíticos (`trajectory.SpeedProfile`): cada
  segmento parte e chega em repouso; nas aproximações, pico até `v_peak`, descida monotónica até
  `v_contact` antes de `final_approach + approach_guard` e `v_contact` até ao contacto.
  Home ↔ pose de espera: movimento em juntas de jerk mínimo, com duração escolhida para manter o
  TCP abaixo de `v_peak` e as juntas abaixo de `qdot_max`.
- **Preflight (FR-05 b).** Antes de mexer, IK de todas as poses e de todas as amostras dos
  segmentos; recusa com motivo se não houver solução, se violar gamas, se mudar de configuração
  entre amostras (`max_ik_step`) ou se se aproximar de uma singularidade.
- **Singularidade do punho (FR-07, PR-07).** Com a ferramenta vertical, o anel q5 = 0 cruza a
  fila 1 e os lugares x1 e o1 entre a altura de preensão e a de voo, por isso essas descidas
  passam inevitavelmente por ele. A descida é uma translação pura, sem rotação comandada: q4 e q6
  ficam constantes e a IK analítica é contínua. Com `wrist_pass: true` esse cruzamento é
  tolerado (|q5| < `wrist_band_deg`), e qualquer outra aproximação abaixo de `sigma_min` é recusada
  ou abortada. Com `wrist_pass: false` essas casas são recusadas com motivo. O T-08 b usa
  `singularity_test`, sem tolerância e com `sigma_abort`.
- **Home.** `q = 0` é singular (q5 = 0); home é agora `[0, -0.3, 0.4, 0, 0.7, 0]`, com a
  ferramenta vertical, fora do tabuleiro e σmin ≈ 0.11.
- **Paragem (FR-08).** `stop` substitui de imediato o objetivo do controlador por um "hold" na
  posição atual e o programa fica parado até `resume`; depois recua para home.
- **Falhas (FR-07).** Preensão falhada (`finger_joint1` fora de `grasp_min..grasp_max`), marca
  perdida durante o transporte, erro do controlador (código do `FollowJointTrajectory`) ou
  singularidade: hold, subida vertical até à altura de voo, home, tempo de recuperação registado.
