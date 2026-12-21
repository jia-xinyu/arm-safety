#!/bin/bash
# Headless demo: Panda Gazebo simulator + the authors' NUSmain controller on one experiment,
# then docker/analyze_run.py on the authors' CSV log. Prints "[demo] RESULT: PASS|FAIL".
set -u
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash

PKG=/catkin_ws/src/arm-safety
TRAJ=${TRAJ:-0_evaluation}
OUT=${ARM_OUT:-$(mktemp -d)}
SIM_TIMEOUT=${SIM_TIMEOUT:-600}
mkdir -p "$OUT"
echo "[demo] experiment=$TRAJ output=$OUT"

roslaunch "$PKG/docker/sim_headless.launch" > "$OUT/gazebo.log" 2>&1 &
SIM_PID=$!

cleanup() {
  kill -INT "$SIM_PID" 2>/dev/null
  sleep 5
  kill -KILL "$SIM_PID" 2>/dev/null
  pkill -KILL -u "$(id -u)" gzserver 2>/dev/null
  pkill -KILL -u "$(id -u)" rosmaster 2>/dev/null
}
trap cleanup EXIT

# Wait for the simulated robot's joint states (simulator ready).
ready=0
for _ in $(seq 1 120); do
  if timeout 5 rostopic echo -n 1 /panda_simulator/custom_franka_state_controller/joint_states > /dev/null 2>&1; then
    ready=1; break
  fi
  sleep 2
done
if [ "$ready" != 1 ]; then
  echo "[demo] simulator did not start; last lines of gazebo.log:"; tail -n 30 "$OUT/gazebo.log"
  echo "[demo] RESULT: FAIL (simulator not ready)"; exit 1
fi
echo "[demo] simulator ready"
sleep 5   # let force_neutral_pose.py finish

# Controller parameters: the bundled config, optionally with the obstacle removed from the MPC (baseline).
cp "$PKG/config/experiments/$TRAJ.yaml" "$OUT/traj.yaml"
if [ "${NO_OBSTACLE:-0}" = 1 ]; then
  sed -i 's/^if_obs_\([0-9]*\):[[:space:]]*1/if_obs_\1: 0/' "$OUT/traj.yaml"
  echo "[demo] baseline: obstacles ignored by the MPC"
fi
rosparam load "$PKG/config/hw_sim_mpc.yaml"
rosparam load "$OUT/traj.yaml"

start=$(date +%s)
timeout "$SIM_TIMEOUT" rosrun arm-safety NUSmain > "$OUT/controller.log" 2>&1
rc=$?
echo "[demo] controller exited with code $rc after $(( $(date +%s) - start )) s (wall)"
grep -E "Horizon|Obstacle:|Completed|Exited|ERROR" "$OUT/controller.log" | sort | uniq -c | head -20

cp "$PKG/log/data/sim_data.csv" "$PKG/log/data/sim_param.csv" "$OUT/" 2>/dev/null
python3 "$PKG/docker/analyze_run.py" "$OUT/sim_data.csv" "$OUT/traj.yaml" \
  --d-th "${D_TH:-0.02}" --ee-tol "${EE_TOL:-0.03}" --urdf "$PKG/robot/panda_arm_hand.urdf"
