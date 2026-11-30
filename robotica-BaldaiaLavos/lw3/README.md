# LW3 — controlo de velocidade do UFACTORY Lite 6 numa circunferência

Grupo Baldaia–Lavos, PL2. A implementação avaliada é [`velocity_control.py`](../../src/lite6_velocity/lite6_velocity/velocity_control.py), no pacote **`lite6_velocity`**. Usa a cinemática direta da LW1 (`lite6_kinematics`) e a inversa da LW2 (`lite6_ik`). A ferramenta de medição (Parte C) é o pacote separado **`lite6_vel_tools`** ([`measure.py`](../../src/lite6_vel_tools/lite6_vel_tools/measure.py)). [Relatório LaTeX conjunto](../relatorio/main.tex).

## Algoritmo

O end-effector segue uma circunferência horizontal, com a ferramenta a apontar para baixo. Em cada instante `t`, `circle_reference` dá a pose desejada `T_d` (ponto na circunferência) e o twist desejado `V_d = [v; w]` (tangente, `w = 0`). O `jacobian(q)` é o **Jacobiano geométrico** 6×6, montado a partir dos referenciais da LW1: para cada junta (todas de rotação), a coluna é `[z_{i-1} × (p_6 − o_{i-1}); z_{i-1}]`.

A velocidade das juntas vem de inverter o Jacobiano:
- **malha aberta:** `qdot = J⁻¹ · V_d`;
- **malha fechada:** `qdot = J⁻¹ · (V_d + Kp · erro_de_pose)`, que corrige a deriva.

O nó `VelocityNode` é uma máquina de estados `moving_to_start → running → done`, com duas paragens de segurança: `singular` se o menor valor singular de `J` (via SVD) cai abaixo de `SIGMA_MIN`, e `too_fast` se a velocidade de junta comandada excede `QDOT_MAX`. Constantes escolhidas pelo grupo: `KP = 5.0`, `DT = 0.02`, `QDOT_MAX = 0.8`, `SIGMA_MIN = 0.05` (justificação no relatório, Parte B e E.2).

## Ficheiros de evidência

| Ficheiro | Conteúdo |
|---|---|
| [`velocity_control.py`](velocity_control.py) | Cópia da implementação avaliada (Partes A, B e o nó). |
| [`measure.py`](measure.py) | Cópia da ferramenta de medição (Parte C), do pacote `lite6_vel_tools`. |
| [`C1_closed.csv`](C1_closed.csv) / [`.png`](C1_closed.png) | C1, malha fechada, 3 voltas (Gazebo). |
| [`C1_open.csv`](C1_open.csv) / [`.png`](C1_open.png) | C1, malha aberta, 3 voltas (Gazebo). |
| [`C3_closed.csv`](C3_closed.csv) / [`.png`](C3_closed.png) | C3 (perto da base): o nó pára em `too_fast` ao fim de ~1 s. |

Cada linha do CSV tem: `t`, a pose desejada e a real, o erro de posição (total, no plano e em z), o erro de orientação, `sigma(J)`, a maior velocidade de junta, e os seis ângulos e velocidades de junta.

**A completar** (mesma receita): `C2_closed`, `C2_open`, a circunferência própria (Parte A.2), as corridas no braço real (sufixo `_real`) e o vídeo (`lw3_vel_real.mp4`).

## Resultados principais (Gazebo)

- **C1 malha fechada:** erro de posição médio **3,3 mm** (máx 5,4 mm), orientação < 0,02°, `sigma(J)` ≈ 0,13, máx |qdot| ≈ 0,50 rad/s. O círculo real assenta sobre o desejado.
- **C1 malha aberta:** erro de posição médio **15,3 mm** (máx 24,1 mm) — cerca de **5× pior** que a fechada, com `sigma(J)` e |qdot| praticamente iguais. A diferença vem só da lei de controlo: a aberta deixa a deriva acumular.
- **C3 (perto da base):** a velocidade de junta comandada dispara e o nó pára em **`too_fast` aos 0,98 s** (de 12 s), protegendo o braço — o comportamento pretendido pelas constantes.

## Repetir

Depois de `git pull` e `lab build`, abrir nova shell no contentor. Três terminais:

1. `lab sim-lite` (Gazebo).
2. `ros2 run lite6_vel_tools measure --ros-args -p use_sim_time:=true -p out:=src/C1_closed` (gravação; arrancar **antes** do movimento).
3. `ros2 run lite6_velocity vel_node --ros-args -p use_sim_time:=true -p circle:=C1 -p law:=closed -p laps:=3`.

Trocar `circle:=` (C1, C2, C3) e `law:=` (open, closed), e um `out:=` novo por corrida; a circunferência própria usa `-p center:="[0.25, 0.0, 0.25]" -p radius:=0.04` em vez de `circle:=`. No braço real, trocar o terminal 1 por `lab real <IP_DO_ROBO>` e tirar `use_sim_time`, depois de validar em Gazebo e cumprir a LW0 Parte 1 §3. A ferramenta escreve `<out>.csv`/`.png` e pára ao fim da corrida; os ficheiros foram copiados para esta pasta sem edição.
