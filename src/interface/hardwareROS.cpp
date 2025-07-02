/*! 
 * @file hardwareROS.cpp
 * @brief Interface of Franka Hardware
 */

#include "hardwareROS.h"

/*!
 * Initialize hardware
 */
hardwareROS::hardwareROS(ros::NodeHandle &nh, franka::Robot *arm)
                        : commonBridge(nh), armHW_(arm) {
  // Set task priority
  setScheduler();

  // Set common modules
  initCommon("hw_data", "hw_param");
}


/*!
 * Configure the scheduler for real time priority (done in the constructor)
 * This function is adapted from Cheetah-Software "HardwareBridge.cpp".
 * https://github.com/mit-biomimetics/Cheetah-Software.git
 */
void hardwareROS::setScheduler() {
  std::cout << "[Hardware Bridge] Setup RT Scheduler. " << std::endl;
  struct sched_param params;
  params.sched_priority = TASK_PRIORITY;
  if (sched_setscheduler(0, SCHED_FIFO, &params) == -1) {
    throw std::runtime_error("[Hardware Bridge] [ERROR] Failed to set the scheduler.");
  }
}


/*!
 * Initialize hardware
 */
void hardwareROS::init() {
  for(int i = 0; i < 10; ++i) {
    getHWDataOnce();      // important, call all the callbacks
    this->q_data_shared_ = this->jointData_.q;      // initial position
    this->v_data_shared_ = this->jointData_.v;      // 0
    this->tau_data_shared_ = this->jointData_.tau;  // 0, without gravity
  }
  initMPC();

  if (this->envParam_.if_dyn_obs) {
#if defined(WITH_VISP)
    std::string file_name = "/log/data/cMf.yaml";
    imgDetector_.init(THIS_PROJECT + file_name);
#else
    throw std::runtime_error(
      "[Hardware Bridge] [ERROR] ViSP (with RealSense, AprilTag, and X11) is not installed completely.");
#endif
  }
}


/*!
 * Run hardware (no need to set mutex)
 */
void hardwareROS::run() {
  // Thread [0]: print tasks (2 Hz)
  PrintTaskStatus statusTask(&taskManager, .5);
  statusTask.start();

  // Thread [1]: Log command & data (1000 Hz)
  PeriodicMemberFunction<hardwareROS> logTask(
      &taskManager, this->ctrlParam_.dt, "Log loop", &hardwareROS::logController, this);
  logTask.start();

  // Thread [2]: Environment (50 Hz, camera 30 fps)
  PeriodicMemberFunction<hardwareROS> envTask(
      &taskManager, 0.02, "Env loop", &hardwareROS::moveObstacle, this);
  envTask.start();

  // Thread [3]: MPC (20 Hz)
  PeriodicMemberFunction<hardwareROS> mpcTask(
      &taskManager, this->dtMPC_, "MPC loop", &hardwareROS::runMPC, this);
  mpcTask.start();

  // Thread [4]: Hardware Interafce (1000 Hz)
  setHWJointLoop();   // block until the test is completed


  /* ---------------------- Exit ---------------------- */
  taskManager.stopAll();
  std::cout << "[Hardware Bridge] Exited all threads. "
            << "Press \033[1;32mCtrl + C\033[0m to leave. " << std::endl;
  exit(0);  // 0 denotes normal exit
}


/*!
 * [Thread 1]: Log commands and measurements
 */
void hardwareROS::logController() {
  logParameter();
  logCommandData();
}


/*!
 * [Thread 2]: Move dynamic obstacles (idx = 0)
 */
void hardwareROS::moveObstacle() {
  if (this->envParam_.if_dyn_obs) {
#ifdef WITH_VISP
    Mat4<double> cMo;

    if (imgDetector_.update(cMo)) {
      Mat4<double> fMo = imgDetector_.fMc * cMo;  // T_fo = T_fc * T_co
      this->envParam_.geometries[0].oxyz << fMo(0,3), fMo(1,3), fMo(2,3);
    } // otherwise keep p_obs_shared_
#endif
  }
  // pretty_print(this->p_obs_shared_, std::cout, "Obstacle position (m):");
}


/*!
 * [Thread 3]: Run MPC
 */
void hardwareROS::runMPC() {
  computeMPC();
}


/* ---------------------- Command : joint, gripper ---------------------- */
/*!
 * [Thread 4]: Read robot states & Send torque commands
 */
void hardwareROS::setHWJointLoop() {
  // Lamada function (C++11)
  auto torque_callback = [&](const franka::RobotState& state,
                        franka::Duration period) -> franka::Torques {
    // Get states
    this->jointData_.q = Vec7<double>::Map(&state.q[0], 7);   // const state
    this->jointData_.v = Vec7<double>::Map(&state.dq[0], 7);
    this->jointData_.tau = Vec7<double>::Map(&state.tau_J[0], 7);

    robotData_.tau_ext = Vec7<double>::Map(&state.tau_ext_hat_filtered[0], 7); // log
    (void)period;

    // Core function
    std::array<double, 7> tau_motor{};  // final torque sent to motor (no gravity)
    Vec7<double>::Map(tau_motor.data(), 7) = computeLowCtrl();

    // If the end-effector is configured correctly, the robot should not move
    if (getIsCompleted()) {
      std::cout << std::endl << "[Hardware Bridge] Completed test. Shutting down ..." << std::endl;
      return franka::MotionFinished(franka::Torques(tau_motor));
    }

    return tau_motor;
  };

  // Loop (1000 Hz, disable low-pass filter)
  const double frequency = 1. / this->low_dt_;
  if ( abs(frequency - franka::kMaxCutoffFrequency) > 1e-3 ) {
    throw std::runtime_error("[Hardware Bridge] [ERROR] Unmatched frequency. Should be 1 kHz.");
  }

  armHW_->control(torque_callback, frequency);
}


/* ---------------------- State ---------------------- */

/*!
 * Read robot states. Printing to std::cout cause a delay, 
 * which should not exist in a control loop.
 */
void hardwareROS::getHWDataLoop() {
  // Lamada function (C++11)
  auto state_callback = [&](const franka::RobotState& state) {
    this->jointData_.q = Vec7<double>::Map(&state.q[0], 7);   // const state
    this->jointData_.v = Vec7<double>::Map(&state.dq[0], 7);
    this->jointData_.tau = Vec7<double>::Map(&state.tau_J[0], 7);

    this->robotData_.tau_ext = Vec7<double>::Map(&state.tau_ext_hat_filtered[0], 7);

    return true;
  };
  
  // Loop
  armHW_->read(state_callback);
}

void hardwareROS::getHWDataOnce() {
  franka::RobotState state = armHW_->readOnce();
  this->jointData_.q = Vec7<double>::Map(state.q.data(), 7);
  this->jointData_.v = Vec7<double>::Map(state.dq.data(), 7);
  this->jointData_.tau = Vec7<double>::Map(state.tau_J.data(), 7);

  this->robotData_.tau_ext = Vec7<double>::Map(state.tau_ext_hat_filtered.data(), 7);
}

