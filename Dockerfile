# arm-safety (Jia, Wang, Yang, Pan, Yu, "Multi-Layered Safety of Redundant Robot Manipulators Via
# Task-Oriented Planning and Control", ICRA 2025) on ROS 1 Noetic / Ubuntu 20.04, CPU only, headless.
#
# Build:   docker build -t osrr/jia-xinyu__arm-safety:demo .
#
# Demo:    starts the Panda Gazebo simulator (justagist/panda_simulator, no GUI, no RViz), then the
#          authors' controller node NUSmain with the bundled config (task-oriented MPC, solver_type 4,
#          multiple shooting, N = 50, dt = 0.05 s) on the experiment given by TRAJ (default 0_evaluation:
#          the paper's Sec. V-A sphere-avoidance evaluation, Fig. 4). The node runs until the reference
#          trajectory ends and exits; docker/analyze_run.py reads the authors' log (log/data/sim_data.csv)
#          and prints the minimum link-obstacle distance, the final end-effector error and the MPC solve
#          time, ending with "[demo] RESULT: PASS|FAIL".
#          docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/jia-xinyu__arm-safety:demo
#          docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <out>:/out -e ARM_OUT=/out osrr/jia-xinyu__arm-safety:demo
#          env: TRAJ (config/experiments/<TRAJ>.yaml, default 0_evaluation), ARM_OUT (results dir,
#               default a fresh temporary dir), D_TH (m, safety threshold, default 0.02 = paper's d_th1),
#               EE_TOL (m, final end-effector error, default 0.03), NO_OBSTACLE=1 (baseline: the obstacle
#               is ignored by the MPC, which is expected to FAIL the distance check)
#          Unit tests of the controllers: docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#               osrr/jia-xinyu__arm-safety:demo bash -lc 'rosrun arm-safety test_common'
#
# qpOASES is linked by name (-lqpOASES): LIBRARY_PATH points the linker at /opt/openrobots/lib.
# Dependencies: Pinocchio 3.4.0, Coal 3.0.1 (HPP-FCL compatibility), CasADi 3.6.7 (IPOPT with MUMPS, qpOASES)
# from the robotpkg apt repository instead of source builds; IPOPT uses MUMPS, not the HSL solvers of the
# authors' install guide (HSL needs a licence). Crocoddyl (only for the RA-L ADMM/FDDP solvers) and ViSP
# (only for the real camera) are switched off. Builds with 3 parallel jobs.

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# The base image's ROS apt source is snapshots.ros.org: switch to packages.ros.org with the current ros.key.
# Add robotpkg for Pinocchio 3.4.0 / Coal / CasADi built against each other.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && curl -fsSL http://robotpkg.openrobots.org/packages/debian/robotpkg.asc \
       | gpg --dearmor -o /usr/share/keyrings/robotpkg.gpg \
    && echo "deb [arch=amd64 signed-by=/usr/share/keyrings/robotpkg.gpg] http://robotpkg.openrobots.org/packages/debian/pub focal robotpkg" \
       > /etc/apt/sources.list.d/robotpkg.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        robotpkg-coal=3.0.1 robotpkg-casadi=3.6.7 robotpkg-qpoases=3.2.1r1 robotpkg-pinocchio=3.4.0 \
        robotpkg-py38-pinocchio=3.4.0 robotpkg-py38-casadi=3.6.7 robotpkg-py38-coal=3.0.1 \
        ros-noetic-libfranka ros-noetic-franka-ros ros-noetic-gazebo-ros-control \
        ros-noetic-effort-controllers ros-noetic-joint-state-controller ros-noetic-rospy-message-converter \
        ros-noetic-panda-moveit-config python3-catkin-tools python3-pip python3-future git \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir "numpy<1.25" numpy-quaternion==2020.5.11.13.33.35

ENV CMAKE_PREFIX_PATH=/opt/openrobots \
    LD_LIBRARY_PATH=/opt/openrobots/lib \
    LIBRARY_PATH=/opt/openrobots/lib \
    PYTHONPATH=/opt/openrobots/lib/python3.8/site-packages \
    PATH=/opt/openrobots/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin

# Panda Gazebo simulator and its dependencies, pinned to the commits of the noetic branches.
WORKDIR /catkin_ws/src
RUN git clone -b noetic-devel https://github.com/justagist/panda_simulator.git \
    && git -C panda_simulator checkout 6cec91d \
    && git clone -b v0.7.1-dev https://github.com/justagist/franka_ros_interface.git \
    && git -C franka_ros_interface checkout bf4660f \
    && git clone https://github.com/justagist/franka_panda_description.git \
    && git -C franka_panda_description checkout 6233561 \
    && git clone https://github.com/orocos/orocos_kinematics_dynamics.git \
    && git -C orocos_kinematics_dynamics checkout b35c424e

# Build the simulator first (own layer). panda_gazebo needs KDL::Joint::getInertia(), absent from Ubuntu's
# liborocos-kdl 1.4: like upstream build_ws.sh, build KDL from source at commit b35c424e in the workspace.
RUN source /opt/ros/noetic/setup.bash && cd /catkin_ws \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
         -DBUILD_WITH_CROCODDYL=OFF -DBUILD_WITH_VISP=OFF \
    && catkin build -p 1 -j3 --no-status panda_gazebo panda_sim_controllers panda_sim_custom_action_server

COPY . /catkin_ws/src/arm-safety

RUN useradd -m -u 1000 arm \
    && source /opt/ros/noetic/setup.bash && cd /catkin_ws \
    && catkin build -p 1 -j3 --no-status arm-safety \
    && chmod +x /catkin_ws/src/arm-safety/docker/*.sh /catkin_ws/src/arm-safety/docker/*.py \
    && mkdir -p /catkin_ws/src/arm-safety/log/data \
    && chown -R arm:arm /catkin_ws/src/arm-safety/log /catkin_ws/src/arm-safety/robot

ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER arm
WORKDIR /home/arm
CMD ["/catkin_ws/src/arm-safety/docker/run_demo.sh"]
