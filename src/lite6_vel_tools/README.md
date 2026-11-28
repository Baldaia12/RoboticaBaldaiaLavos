# `lite6_vel_tools` — Labwork 3, Part C (measurement)

The measurement tool for the velocity control of the UFACTORY Lite 6 — Robotics
(02000537), 2026/2027. It is a **package of its own**: it does not touch
`lite6_velocity`; it only listens to it. The handout (Part C) asks the group to
design and write this itself.

## What it measures

While `vel_node` moves the arm along the circle, `measure` records, for every
`/joint_states` sample, and writes to a CSV (one row per sample):

| Column | Meaning |
|---|---|
| `t` | time since the circle started (s) |
| `ref_x/y/z`, `act_x/y/z` | desired pose (from `/lite6_vel/reference`) and actual pose (your LW1 FK on the measured angles), position in {0} |
| `e_pos` | total position error ‖p_d − p_act‖ (m) |
| `e_xy`, `e_z` | position error split into horizontal (in-plane) and vertical (z) |
| `e_ang` | orientation error (rad): angle of the rotation from actual to desired |
| `sigma` | smallest singular value σ(J) of the Jacobian — the distance to a singularity |
| `qd_max` | largest ‖joint speed‖ at that instant (rad/s) |
| `q1..q6`, `qd1..qd6` | joint angles (rad) and joint speeds (rad/s) |

Joint speeds come from `/joint_states` if the driver reports them, otherwise
from finite differences of the angles.

If **matplotlib** is installed it also writes a `.png` with six panels: the x–y
path (desired vs actual), the position error, the orientation error, the joint
speeds (with ±`QDOT_MAX`), the largest joint speed, and σ(J) (with `SIGMA_MIN`).
These are the figures for the report (analysis E): open vs closed loop, and why
C3 trips on the singularity.

## Build (once, in the container)

```bash
git pull
lab build
```

Open a new shell afterwards.

## Run

Three terminals. The clock must match, so in Gazebo pass `use_sim_time:=true` to
**both** `vel_node` and `measure`.

**Gazebo**

```bash
# terminal 1
lab sim-lite
# terminal 2 - the measurement tool (start it first, so it catches 'running')
ros2 run lite6_vel_tools measure --ros-args -p use_sim_time:=true -p out:=C1_closed
# terminal 3 - the control node
ros2 run lite6_velocity vel_node --ros-args -p use_sim_time:=true -p circle:=C1 -p law:=closed -p laps:=3
```

**Real arm** (only after Gazebo is validated — Labwork 0 part 1 §3). Terminal 1:
`lab real 192.168.1.xxx`. Then run `measure` and `vel_node` **without**
`use_sim_time`:

```bash
ros2 run lite6_vel_tools measure --ros-args -p out:=C1_closed_real
ros2 run lite6_velocity vel_node --ros-args -p circle:=C1 -p law:=closed -p laps:=3
```

The tool writes `<out>.csv` and `<out>.png` in the current directory and stops
by itself when the run ends (`done`, `singular`, `too_fast`). `out` defaults to
a timestamp. Start `measure` **before** `vel_node` publishes `running` to catch
the whole circle; the status topic is latched, so a slightly late start still
works. Ctrl+C also flushes whatever was captured.

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `out` | timestamp | base name of the `.csv`/`.png` files |
| `autostop` | `true` | stop the node when the run reaches a terminal status |

## A suggested set of runs (analysis E)

For each circle C1, C2, C3, and for `law:=open` and `law:=closed`:

```bash
ros2 run lite6_vel_tools measure --ros-args -p use_sim_time:=true -p out:=C1_open
ros2 run lite6_velocity vel_node --ros-args -p use_sim_time:=true -p circle:=C1 -p law:=open -p laps:=3
```

Expected: closed loop tracks far better than open (smaller `e_pos`); C3 drives
σ(J) toward `SIGMA_MIN` and `qd_max` up, tripping `singular`/`too_fast`.
