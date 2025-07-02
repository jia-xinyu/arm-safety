/*! 
 * @file simulationROS.cpp
 * @brief Interface of Gazebo simulation 
 */

#include "simulationROS.h"

/*!
 * Constructor
 */
simulationROS::simulationROS(ros::NodeHandle &nh) : commonBridge(nh) {
  // Set ROS interface
  initRosInterface();
  
  // Set common modules
  initCommon("sim_data", "sim_param");
}


/*!
 * Initialize ROS topics (done in the constructor)
 */
void simulationROS::initRosInterface() {
  // ROS publisher
  pub_joint_ = this->nh_.advertise<franka_core_msgs::JointCommand>(
                            "/panda_simulator/motion_controller/arm/joint_commands", 1);

  // ROS subscriber (callback)
  sub_joint_ = this->nh_.subscribe("/panda_simulator/custom_franka_state_controller/joint_states", 1, 
                            &simulationROS::joint_callback, this);
  sub_robot_ = this->nh_.subscribe("/panda_simulator/custom_franka_state_controller/robot_state", 1, 
                            &simulationROS::robot_callback, this);
  
  // Joint command topic
  joint_cmd_msg_.names.resize(7);     joint_cmd_msg_.position.resize(7);
  joint_cmd_msg_.velocity.resize(7);  joint_cmd_msg_.effort.resize(7);
  for (int i = 0; i < 7; ++i) joint_cmd_msg_.names[i] = joint_names_[i];
}


/*!
 * Initialize simulation
 */
void simulationROS::init() {
  for(int i = 0; i < 10; ++i) {
    ros::spinOnce();      // important, call all the callbacks
    this->q_data_shared_ = this->jointData_.q;      // initial position
    this->v_data_shared_ = this->jointData_.v;      // 0
    this->tau_data_shared_ = this->jointData_.tau;  // 0, without gravity
  }

  initMPC();
}


/*!
 * Run simulation (no need to set mutex)
 */
void simulationROS::run() {
  control_execute.store(true, std::memory_order_release);

  // Thread [1]: Log command & data (1000 Hz)
  log_thread_ = std::make_unique<std::thread>(&simulationROS::logController, this);

  // Thread [2]: Environment (50 Hz, camera 30 fps)
  obs_thread_ = std::make_unique<std::thread>(&simulationROS::moveObstacle, this);

  // Thread [3]: MPC (20 Hz)
  mpc_thread_ = std::make_unique<std::thread>(&simulationROS::runMPC, this);

  // Thread [4]: Gazebo Interafce (1000 Hz)
  low_thread_ = std::make_unique<std::thread>(&simulationROS::runLowCtrl, this);

  // Set 8 threads for callback functions
  ros::AsyncSpinner spinner(8);
  spinner.start();

  // Exit threads
  std::cout << "[Simulation Bridge] Starting test ...  " << std::endl;
  obs_thread_->join();  mpc_thread_->join();
  low_thread_->join();  log_thread_->join();
  std::cout << "[Simulation Bridge] Exited all threads. " << std::endl;
}


/*!
 * [Thread 1]: Log commands and measurements
 */
void simulationROS::logController() {
  while (control_execute.load(std::memory_order_acquire) && ros::ok()) {
    Timer timer;

    // Core function
    logParameter();
    logCommandData();

    // Exit the loop
    if (getIsCompleted()) {
      std::cout << "[Simulation Bridge] Completed test. "
                << "Stopping [Log] thread ..." << std::endl;
      break;
    }
    ros::Duration( this->ctrlParam_.dt ).sleep();   // low-level (1000 Hz)
  }
}


/*!
 * [Thread 2]: Move dynamic obstacles
 */
void simulationROS::moveObstacle() {
  if (this->envParam_.if_dyn_obs) {
    static int iter(0);
    const double dt = 0.02;
    auto& geoms = this->envParam_.geometries;
    
    while (control_execute.load(std::memory_order_acquire) && ros::ok()) {
      // Obstacle trajectory
      for (size_t i = 0; i < geoms.size(); ++i){
        if (geoms[i].oxyz.isApprox(geoms[i].target, 1e-3))  continue;
        if (iter*dt > geoms[i].tstart)  geoms[i].oxyz += geoms[i].velocity;
        // pretty_print(geoms[i].oxyz, std::cout, "Obstacle position (m):");
      }

      iter++;

      // Exit the loop
      if (getIsCompleted()) {
        std::cout << "[Simulation Bridge] Completed test. "
                  << "Stopping [Obstacle] thread ..." << std::endl;
        break;
      }
      ros::Duration( dt ).sleep();  // 50 Hz
    }
  }
}


/*!
 * [Thread 3]: Run MPC
 */
void simulationROS::runMPC() {
  while (control_execute.load(std::memory_order_acquire) && ros::ok()) {
    Timer timer;

    // Core function
    computeMPC();
    plotToRViz();   // time spent: 1e-5 ~ 2e-5 (s)

    // If the end-effector is configured correctly, the robot should not move
    if (getIsCompleted()) {
      std::cout << "[Simulation Bridge] Completed test. "
                << "Stopping [MPC] thread ..." << std::endl;
      break;
    }

    // Thread frequency
    double t_used = timer.getSeconds();
    double t_rest = this->dtMPC_ - t_used;
    if (t_rest > 0.)  ros::Duration(t_rest).sleep();  // faster than expected
    // std::cout << "[Simulation Bridge] MPC running time: " << timer.getSeconds() << "s" << std::endl;
  }
}


/*!
 * [Thread 4]: Run low-level controllers
 */
void simulationROS::runLowCtrl() {
  while (control_execute.load(std::memory_order_acquire) && ros::ok()) {
    Timer timer;

    // Core function
    Vec7<double> tau_motor = computeLowCtrl();  // final torque sent to motor (no gravity)
    setSimJoint(tau_motor, JointMode::Torque);

    // if EE is configured correctly, robot should not move
    if (getIsCompleted()) {
      std::cout << "[Simulation Bridge] Completed test. "
                << "Stopping [LowCtrl] thread ..." << std::endl;
      break;
    }
    
    // Thread frequency
    double t_used = timer.getSeconds();
    double t_rest = this->low_dt_ - t_used;
    if (t_rest > 0.)  ros::Duration(t_rest).sleep();  // faster than expected
    // std::cout << "[Simulation Bridge] Low-level running time: " << timer.getSeconds() << "s" << std::endl;
  }
}


/* ---------------------- Command : joint, gripper ---------------------- */

/*!
 * Send joint commands to Gazebo via ROS topics
 * @param command : command from MPC
 * @param mode : control mode (default is torque)
 */
bool simulationROS::setSimJoint(const Vec7<double>& command, const JointMode& mode) {
  switch (mode) {
    case JointMode::Position:
      joint_cmd_msg_.mode = joint_cmd_msg_.POSITION_MODE;
      for (int i = 0; i < 7; ++i) joint_cmd_msg_.position[i] = command[i];
      break;

    case JointMode::Velocity:
      joint_cmd_msg_.mode = joint_cmd_msg_.VELOCITY_MODE;
      for (int i = 0; i < 7; ++i) joint_cmd_msg_.velocity[i] = command[i];
      break;

    case JointMode::Torque:
      joint_cmd_msg_.mode = joint_cmd_msg_.TORQUE_MODE;
      for (int i = 0; i < 7; ++i) joint_cmd_msg_.effort[i] = command[i];
      break;

    default:
      throw std::runtime_error("[Simulation Bridge] [ERROR] Unsupported joint control mode.");
  }
  // pretty_print(command, std::cout, "tau_des_low");

  // Publish commands
  pub_joint_.publish(joint_cmd_msg_);
  return true;
}


/* ---------------------- State : callback functions ---------------------- */

/*!
 * Joint state - pos, vel, tau; Gripper state - pos
 */
void simulationROS::joint_callback(const sensor_msgs::JointState& msg) {
  // Joint
  for(int i = 0; i < 7; ++i) {
    auto it = std::find(msg.name.begin(), msg.name.end(), joint_names_[i]);
    int idx = std::distance(msg.name.begin(), it);
    this->jointData_.q[i] = msg.position[idx];
    this->jointData_.v[i] = msg.velocity[idx];
    this->jointData_.tau[i] = msg.effort[idx];
  }

  // Gripper
  for(int i = 0; i < 2; ++i) {
    auto it = std::find(msg.name.begin(), msg.name.end(), gripper_names_[i]);
    int idx = std::distance(msg.name.begin(), it);
    this->robotData_.q_gripper[i] = msg.position[idx];
  }
}


/*!
 * Robot state - estimated external torque
 */
void simulationROS::robot_callback(const franka_core_msgs::RobotState& msg) {
  for(int i = 0; i < 7; ++i) {
    this->robotData_.tau_ext[i] = msg.tau_ext_hat_filtered[i];
  }
}
