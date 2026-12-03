#!/usr/bin/env bash
# LW3 - every Gazebo run the handout asks for, one after the other.
# Inside the container, from ~/dev_ws, with `lab sim-lite` running in another terminal:
#     bash src/lite6_vel_tools/run_gazebo_lw3.sh             all the runs
#     bash src/lite6_vel_tools/run_gazebo_lw3.sh E2          only the runs whose name contains E2
# Each run starts `measure` and then the node; the files land in src/<name>.csv/.png.
set -u
ONLY="${1:-}"
SIM="-p use_sim_time:=true"
INST="$HOME/dev_ws/install"
MEAS="$INST/lite6_vel_tools/lib/lite6_vel_tools/measure"
VEL="$INST/lite6_velocity/lib/lite6_velocity/vel_node --ros-args $SIM"
IKF="$INST/lite6_vel_tools/lib/lite6_vel_tools/ik_follow --ros-args $SIM"
OWN="-p center:=[0.25,0.0,0.25] -p radius:=0.04"

one() {                                   # one <name> <node command...>
    local name=$1; shift
    if [ -n "$ONLY" ] && [[ "$name" != *"$ONLY"* ]]; then return; fi
    echo; echo "==================== $name ===================="
    "$MEAS" --ros-args $SIM -p out:="src/$name" &
    local m=$!
    sleep 3
    $@ &
    local n=$!
    local waited=0
    while kill -0 $m 2>/dev/null && [ $waited -lt 120 ]; do sleep 1; waited=$((waited + 1)); done
    kill -INT $m 2>/dev/null; wait $m 2>/dev/null      # measure stops by itself; this is a safety net
    kill -INT $n 2>/dev/null; wait $n 2>/dev/null      # the node keeps spinning after 'done'
    sleep 2
}

# Part C.2 and C.3 (P3.1, P3.2, P3.4, P3.5)
one C1_closed       $VEL -p circle:=C1 -p law:=closed -p laps:=3
one propria_closed  $VEL $OWN -p law:=closed -p laps:=3
one C3_closed       $VEL -p circle:=C3 -p law:=closed -p laps:=3
# E.1 - 5 laps of C1 with each law
one C1_closed5      $VEL -p circle:=C1 -p law:=closed -p laps:=5
one C1_open5        $VEL -p circle:=C1 -p law:=open   -p laps:=5
# E.2 - closed loop on C1, 3 values of Kp x 3 values of Dt, 1 lap each
for kp in 2 10 25; do
    for dt in 0.02 0.1 0.3; do
        one "E2_kp${kp}_dt${dt}" $VEL -p circle:=C1 -p law:=closed -p laps:=1 -p kp:=${kp}.0 -p dt:=${dt}
    done
done
# E.3 - C1 following the inverse-kinematics solution in every period
one E3_ik           $IKF -p circle:=C1 -p laps:=3

echo; echo "==== all runs done; files in ~/dev_ws/src (= .\src on Windows) ===="
