# LW3 — controlo de velocidade do UFACTORY Lite 6 numa circunferência

Grupo Baldaia–Lavos, PL2. A implementação avaliada é [`velocity_control.py`](../../src/lite6_velocity/lite6_velocity/velocity_control.py), no pacote **`lite6_velocity`** (o único ficheiro editado do pacote). Usa a cinemática direta da LW1 e a inversa da LW2. As ferramentas do grupo estão no pacote separado **`lite6_vel_tools`**. [Relatório conjunto](../relatorio/robotica.pdf) e [fonte LaTeX autónoma da LW3](../relatorio/main_lw3.tex).

## Método

- **Referência:** `p_d = c + r (cos αt, sin αt, 0)`, `v_d = rα̇ (−sin αt, cos αt, 0)`, `R_d = diag(1, −1, −1)`, `ω_d = 0`.
- **Jacobiano geométrico** a partir dos referenciais da LW1: coluna `i` = `[z_{i−1} × (o_6 − o_{i−1}); z_{i−1}]`. Verificado contra o numérico: erro 2,7×10⁻¹⁰.
- **Leis:** aberta `q̇ = J⁻¹ V_d`; fechada `q̇ = J⁻¹ (V_d + Kp·pose_error)`.
- **Nó:** `moving_to_start → running → done`; paragens `singular` (σ(J) < σ_min), `too_fast` (|q̇ᵢ| > q̇_max), `unreachable`.

**Constantes (as mesmas no Gazebo e no robô):** `KP = 10`, `DT = 0.1`, `QDOT_MAX = 1.5`, `SIGMA_MIN = 0.08`. `DT = 0.1` porque no robô `/joint_states` chega a 10 Hz; `KP = 10` compensa o atraso de ~0,2 s dos ângulos medidos. `SIGMA_MIN = 0.08` fica ligeiramente abaixo do valor inicial da C3 (~0,084): no Gazebo a execução pára em `singular` quando σ desce abaixo de 0,08 e, no robô, pára em `too_fast` no primeiro passo.

## Ferramentas (`src/lite6_vel_tools`)

| Ferramenta | Função |
|---|---|
| [`measure.py`](measure.py) | Regista cada execução. Pose medida: tf `link_base→link_eef` no Gazebo, `/ufactory/robot_states` no robô (sem o offset de TCP, para obter `link_eef`), com o carimbo de tempo da própria pose. Grava também a FK dos mesmos ângulos. |
| [`metrics.py`](metrics.py) | Calcula a partir dos CSV as métricas da Tabela 3 (`er`, `ez`, `eθ`, `es` com `p_d(t)` no mesmo instante) e o `er`/`ez` no fim de cada volta (E.1). |
| [`ik_follow.py`](ik_follow.py) | E.3: o mesmo nó, enviando em cada período a solução da IK para `T_d(t_k)`. |
| [`run_gazebo_lw3.sh`](run_gazebo_lw3.sh) | Corre todas as execuções de Gazebo (C.2, C.3, E.1, E.2, E.3). |

## Registos brutos

| Ficheiros | Conteúdo |
|---|---|
| `C1_closed`, `propria_closed`, `C3_closed` | Gazebo: C.2 e C.3 (P3.1, P3.2, P3.4, P3.5) |
| `C1_closed_real`, `propria_closed_real`, `C3_closed_real` | Robô: Parte D (P3.3, P3.4, P3.5) |
| `C1_closed5`, `C1_open5` (+ `_real`) | E.1: 5 voltas de C1 em cada lei, Gazebo e robô |
| `E2_kp{2,10,25}_dt{0.02,0.1,0.3}` | E.2: 9 pares de `Kp`, `Δt` no Gazebo |
| `E3_ik` | E.3: seguimento por cinemática inversa |
| `lw3_vel_real.mp4` | Vídeo no robô (aprox. 64 s): C1 em malha fechada e depois em malha aberta |

Cada CSV tem uma linha por amostra; cada PNG mostra a trajetória vista de cima, `er`/`ez`/`es`, `eθ`, as seis `q̇ᵢ`, a maior `|q̇ᵢ|` e σ(J).

## Resultados

| Requisito | Medido | |
|---|---|---|
| P3.1 Gazebo, máx er/ez/eθ | C1 0,73 / 0,71 mm / 0,028°; própria 0,61 / 0,71 mm / 0,009° | limiar e alvo |
| P3.2 Gazebo, máx es | C1 8,78 mm; própria 5,93 mm | limiar (alvo só a própria) |
| P3.3 Robô C1, máx er/ez/eθ | 3,84 / 1,67 mm / 0,49° | limiar |
| P3.4 C3 pára | Gazebo `singular` (q̇ 1,30 rad/s); robô `too_fast` (q̇ 0,18 rad/s) | 2/2 |
| P3.5 C1 e própria em `done` | Gazebo e robô | 4/4 |

No robô, a pose do controlador e a nossa FK diferem 2,8 mm e 0,32° com o braço parado (diferença de modelo, como na LW2). Com um conjunto anterior de constantes, a C3 no robô avançou para a base e o braço tocou em si próprio (erro C22); daí `SIGMA_MIN = 0.08`.

## Repetir

Gazebo: terminal 1 `lab sim-lite`; terminal 2 `bash src/lite6_vel_tools/run_gazebo_lw3.sh`. Robô (depois do Gazebo, modo reduzido ativo, uma pessoa na paragem de emergência): terminal 1 `lab real <IP> report_type:=dev`; terminal 2 `ros2 run lite6_vel_tools measure --ros-args -p out:=src/<nome>`; terminal 3 `ros2 run lite6_velocity vel_node --ros-args -p circle:=C1 -p law:=closed -p laps:=3`. Métricas: `python3 src/lite6_vel_tools/lite6_vel_tools/metrics.py robotica-BaldaiaLavos/lw3/*.csv`.
