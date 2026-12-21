---
venue: ICRA
year: 2025
repo: jia-xinyu__arm-safety
url: https://github.com/jia-xinyu/arm-safety
commit: 1002120
paper: Multi-Layered Safety of Redundant Robot Manipulators Via Task-Oriented Planning and Control
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/sim_headless.launch, docker/analyze_run.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: none (simulation; bundled experiment config 0_evaluation)
demo: Panda in headless Gazebo (panda_simulator) driven by the authors' NUSmain with the task-oriented MPC (IPOPT, multiple shooting, N=50) on the paper's sphere-avoidance evaluation (Sec. V-A, Fig. 4); analyze_run.py checks link-obstacle distance > 0.02 m and final EE error < 0.03 m
run_command: docker build -t osrr/jia-xinyu__arm-safety:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/jia-xinyu__arm-safety:demo
result: partial
result_detail: "Full pipeline runs headless (Gazebo + NUSmain + IPOPT MPC); 0_evaluation 4 runs: min link-obstacle distance 0.0189 m once (EE err 0.011 m), -0.081/-0.120/-0.087 m in the others with the arm diverging (EE err 1.1-1.5 m); paper Fig. 4c keeps >= 0.02 m. MPC solve 272-298 ms mean vs paper Fig. 4d 21.4 ms (N=50, multiple shooting); without the obstacle 21.4 ms and EE err 0.011 m"
fixes: ROS apt key/snapshots source replaced by packages.ros.org + current ros.key; Pinocchio 3.4.0/Coal 3.0.1/CasADi 3.6.7/qpOASES from robotpkg apt (py38 casadi/coal pinned for py-pinocchio); LIBRARY_PATH for -lqpOASES; orocos KDL b35c424e built from source for panda_gazebo (Ubuntu KDL 1.4 lacks Joint::getInertia); simulator built in its own layer; Crocoddyl and ViSP off; IPOPT with MUMPS instead of HSL; headless launch without RViz and without MoveIt action servers
image_size: 7.6 GB
build_minutes: 20
work_minutes: 175
date: "2026-12-21"
---

## Summary

The authors' ROS 1 controller (`NUSmain`, task-oriented MPC `safeTaskMPC`, solver_type 4) builds and runs
headless against the Panda Gazebo simulator in Docker on 3 CPUs, on the paper's Sec. V-A evaluation
scenario (`config/experiments/0_evaluation.yaml`: sphere of 0.25 m diameter at (0.6, 0, 0.8), q_0 to q_1 in
10 s). The paper's claim for this scenario (Fig. 4c) is that all link-obstacle distances stay above
d_th1 = 0.02 m. In 4 runs this held only approximately once (min 0.0189 m, target reached within 0.011 m);
in the other three the arm pushed into the obstacle model and then diverged. The MPC solve time with the
obstacle was 272-298 ms (mean) against 21.4 ms in Fig. 4d for N = 50, multiple shooting; differences
from the paper: IPOPT with MUMPS (HSL needs a licence), 3 CPUs shared with Gazebo, different CPU. Because the
reference advances one step per MPC solve, the 10 s motion took 54-60 s of simulated time. Result: partial.

## Repository

- C++17 catkin package `arm-safety`; dependencies Pinocchio 3.4.0 + HPP-FCL/Coal 3.0, CasADi (IPOPT, qpOASES),
  optional Crocoddyl 3.0.0 (RA-L ADMM/FDDP solvers) and ViSP (camera), libfranka/franka_ros, and the
  Gazebo simulator `justagist/panda_simulator` (not vendored).
- `src/main.cpp` -> `simulationROS` (4 threads: 1 kHz log, obstacle motion, MPC at `dtMPC` = 0.05 s, 1 kHz
  torque control); `src/controller/ipopt/safeTaskMPC.cpp` is the paper's planner (dMin1 = 0.02 m,
  dMin2 = 0.1 m at lines 62-63); logging to `log/data/sim_data.csv` (`commonBridge.cpp:395-440`).
- No data needed. No upstream Dockerfile. Paper: arXiv 2410.17742.

## Steps

1. Read README, docs/README.md (install guide: IPOPT 3.12.7 with Coin-HSL, qpOASES 3.2.1, CasADi 3.5.5.1,
   Pinocchio 3.4.0, Coal 3.0.0, Crocoddyl 3.0.0), the paper (Sec. V-A, Fig. 4) and the code.
   Target: Fig. 4c/4d, scenario `0_evaluation`, default `hw_sim_mpc.yaml` (solver_type 4, N = 50, dt = 0.05).
   **Pass criterion (fixed before the first run):** every logged link-obstacle distance > 0.02 m during the
   run (paper: "all distances kept beyond a safety threshold of 0.02 m") and final end-effector position
   within 0.03 m of FK(q_1). Also reported, not part of the criterion: MPC solve time vs Fig. 4d
   (multiple shooting, N = 50: 0.0214 s).
2. Dependencies: robotpkg (focal) ships pinocchio 3.4.0, coal 3.0.1, casadi 3.6.7 (with IPOPT from
   Ubuntu's coinor-libipopt, MUMPS) and qpoases 3.2.1, so no source builds. First apt attempt failed:
   `robotpkg-py38-pinocchio : Depends: robotpkg-py38-casadi (= 3.6.7) but it is not going to be installed`
   (build 1) -> pinned py38-casadi 3.6.7 and py38-coal 3.0.1 (py-pinocchio is used only by the analysis).
   The base image's ROS apt source (snapshots.ros.org) was replaced by packages.ros.org with the current key.
3. Simulator workspace as upstream `panda_simulator/build_ws.sh`: panda_simulator 6cec91d (noetic-devel),
   franka_ros_interface bf4660f (v0.7.1-dev), franka_panda_description 6233561; franka_ros/libfranka and
   panda_moveit_config from apt. Only the needed packages are built (`catkin build -p 1 -j3`).
4. Build 2: arm-safety compiled (12 min) but failed to link: `/usr/bin/ld: cannot find -lqpOASES`
   (`src/controller/qpoases/CMakeLists.txt` links by name) -> `LIBRARY_PATH=/opt/openrobots/lib`.
5. Build 3: `panda_gazebo` CMake: `Could not find ... orocos_kdl` (catkin searches only CMAKE_PREFIX_PATH).
   Pointing it at Ubuntu's KDL 1.4 (build 4) then failed to compile: `'const class KDL::Joint' has no
   member named 'getInertia'` (kdl_methods.cpp:119) -> like upstream build_ws.sh, KDL built from source at
   orocos_kinematics_dynamics b35c424e. Simulator moved to its own layer before `COPY .`. Build 5 OK.
   Crocoddyl and ViSP off (`-DBUILD_WITH_CROCODDYL=OFF -DBUILD_WITH_VISP=OFF`): neither is used by the
   ICRA planner (solver_type 4).
6. Demo: `docker/sim_headless.launch` (panda_world.launch with gui/headless, no RViz), `docker/run_demo.sh`
   waits for `/panda_simulator/custom_franka_state_controller/joint_states`, loads the same parameters as
   `launch/demo_mpc.launch`, runs `NUSmain` (exits by itself when the trajectory ends), copies the CSV and
   runs `docker/analyze_run.py` (columns as in `log/plot_distance.py`; EE "tip" frame rebuilt in
   py-pinocchio exactly as `robotModel.cpp`).
7. Runs 1 and 2 with build 5. The simulator's MoveIt-based action servers crashed
   (`No module named 'moveit_commander'`); they are not used by arm-safety, so build 6 disables them
   (`use_custom_action_servers:=false`). Run 3 with build 6: no errors in gazebo.log.
8. Baseline run 4 (`NO_OBSTACLE=1`: `if_obs_1: 0`, obstacle removed from the MPC). The analyzer then
   printed PASS with distance `inf` (no distances logged); fixed to FAIL when no distances are logged
   (re-evaluated on the same CSV: `RESULT: FAIL (min distance -inf m ...)`), build 7 (14.9 min for
   arm-safety). Run 5: final image, default command without volume, as a check.
9. All containers `--cpus=3`, builds `-j3 -p 1`, CPU only (`NVIDIA_VISIBLE_DEVICES=void`).

## Result

| Quantity | Paper (Fig. 4) | Run 1 | Run 2 | Run 3 | Run 5 | Baseline (no obstacle in MPC) |
| --- | --- | --- | --- | --- | --- | --- |
| Min link-obstacle distance | >= 0.02 m (Fig. 4c) | 0.0189 m | -0.081 m | -0.120 m | -0.087 m | not logged |
| Final EE error to FK(q_1) | - | 0.0106 m | 1.217 m | 1.089 m | 1.491 m | 0.0108 m |
| MPC solve time, N=50 multiple shooting | 0.0214 s (Fig. 4d) | 298 ms mean / 269 median | 290 / 251 | 285 / 255 | 272 / 256 | 21.4 / 21.5 ms |
| Duration of the 10 s motion (sim time) | 10 s | 59.6 s | 58.0 s | 56.8 s | 54.4 s | 10.1 s |
| Verdict | | FAIL (by 1.1 mm) | FAIL | FAIL | FAIL | FAIL (no distances) |

Run 1 excerpt:

```
[demo] controller exited with code 0 after 62 s (wall)
[demo] log rows: 59628 (59.63 s at 1 kHz log), with MPC active: 59373
[demo] collision pairs logged: 10
[demo] min link-obstacle distance: 0.0189 m at t = 45.39 s (threshold d_th1 = 0.02 m); per pair min: 0.580, 0.434, 0.254, 0.124, 0.066, 0.019, 0.081, 0.128, 0.191, 0.191
[demo] MPC solve time: mean 298.2 ms, median 268.7 ms, max 1543.2 ms over 200 distinct solves (MPC period 50 ms)
[demo] EE target [0.813, 0.0, 0.369], final [0.803, 0.0, 0.366], error 0.0106 m (tolerance 0.03 m)
[demo] RESULT: FAIL (min distance 0.0189 m <= 0.02 m; final EE error 0.0106 m < 0.03 m)
```

Run 3 excerpt (runs 2 and 5 similar):

```
[demo] min link-obstacle distance: -0.1196 m at t = 31.78 s (threshold d_th1 = 0.02 m); per pair min: 0.580, 0.441, 0.270, 0.144, -0.002, -0.028, -0.079, -0.120, -0.059, -0.052
[demo] MPC solve time: mean 284.7 ms, median 254.7 ms, max 959.0 ms over 199 distinct solves (MPC period 50 ms)
[demo] EE target [0.813, 0.0, 0.369], final [0.022, 0.629, 0.773], error 1.0890 m (tolerance 0.03 m)
[demo] RESULT: FAIL (min distance -0.1196 m <= 0.02 m; final EE error 1.0890 m >= 0.03 m)
```

In runs 2, 3 and 5 the arm reached the obstacle boundary (d about 0.015-0.02 m around t = 20-28 s, like run 1),
then the joints swung far from the plan (the controller printed `[Collision]: <k> collides with 11` 48 times in run 2 and 22 in run 3,
but also 4 times in run 1, which reached the goal; run 5's controller output was not kept)
(run 2: q1 to -1.3 rad, q7 to -0.3 rad; checked every 4 s of the CSV). In run 1 the arm slid along the
sphere at 0.019-0.022 m and reached the goal, qualitatively like Fig. 4c (one link held at the threshold).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jia-xinyu__arm-safety.git
cd jia-xinyu__arm-safety
docker build -t osrr/jia-xinyu__arm-safety:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/jia-xinyu__arm-safety:demo
# keep the logs (sim_data.csv, controller.log, gazebo.log):
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <out>:/out -e ARM_OUT=/out osrr/jia-xinyu__arm-safety:demo
# other experiments / baseline:
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e TRAJ=1_cabinet osrr/jia-xinyu__arm-safety:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e NO_OBSTACLE=1 osrr/jia-xinyu__arm-safety:demo
```

(`<out>` must be writable by uid 1000.)

## Limitations / notes

- IPOPT uses MUMPS (Ubuntu coinor-libipopt via robotpkg CasADi 3.6.7), not the HSL solvers of the authors'
  guide (Coin-HSL needs a licence); CasADi 3.6.7 instead of 3.5.5.1, Coal 3.0.1 instead of 3.0.0.
- The obstacle-constrained MPC solved in about 0.29 s per step on 3 CPUs shared with Gazebo, 13x the paper's
  0.0214 s (i9-9900K). The same MPC without the obstacle constraints solved in 21.4 ms. Is the slowdown due
  to the collision constraints with MUMPS, the 3-CPU limit, or both? Not confirmed (no run with HSL or
  more CPUs was allowed). Does the slow MPC cause the divergence in runs 2 and 3, through stale commands
  for the 1 kHz controller? Also not confirmed.
- The reference index advances once per MPC solve (`commonBridge.cpp:180`), so a slow MPC stretches the
  trajectory in time (10 s -> about 58 s) rather than dropping reference points.
- Only Sec. V-A (simulation, S2 only) was attempted. Case studies 1-3 are real-hardware experiments
  (Franka robot, RealSense/ViSP); `1_cabinet`, `2_moving_ball`, `3_contact`, `4_balls` configs exist but
  were not run. Crocoddyl-based solvers (RA-L paper) and the `test_common` unit tests were not run.
- Gazebo has no physical obstacle: the sphere exists only in the MPC/collision model (as upstream), so a
  negative distance means the model penetrated, not a simulated contact.
- `skin_Kshape: 0` (repulsion relaxation off) as in the bundled config.
- Build logs and run outputs (builds 1-7, runs 1-5) were kept by the replicators; they are not part of this repository.

## Reviewer note (2026-12-21)

Checked against the logs of runs 1-5: with the obstacle, `RESULT: FAIL` in all four runs (min distance 0.0189 / −0.1196 / −0.0811 / −0.0865 m; final EE error 0.0106 / 1.089 / 1.217 / 1.491 m); MPC solve means 298.2 / 284.7 / 290.1 / 271.7 ms. The obstacle-free run (run 4) has mean solve 21.4 ms and EE error 0.0108 m; its log still prints `PASS (min distance inf …)` because it ran before the analysis-script fix that makes a run with no logged distances FAIL. That 21.4 ms equals the paper's Fig. 4d figure for the obstacle case, but here it is for a different (obstacle-free) case, so it is not a match of the paper's number.

The result stays `partial`: the full pipeline builds and runs, but the Sec. V-A safety claim (distance ≥ 0.02 m) was not reproduced, with IPOPT on MUMPS instead of HSL (licensed) and 3 CPUs; whether either causes the slow solves and divergence was not established. The hardware case studies were not attempted.
