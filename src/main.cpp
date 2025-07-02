/*! 
 * @file main.cpp
 * @brief Main function for Gazebo simulation or Hardware
 */

#include "simulationROS.h"
#include "hardwareROS.h"
#include "utilities/utilities_print.h"

#include "tools/examples_common.h"  // initialize hardware

int main(int argc, char **argv) {
  // ROS handle
  ros::init(argc, argv, "panda_mpc_ctrl");
  ros::NodeHandle nh;

  // Initial joint configuration (q_0)
  std::vector<double> q_0;  Vec7<double> q_init;
  if (nh.getParam("q_0", q_0)) {
    q_init = Vec7<double>::Map(q_0.data(), 7);
    pretty_print(q_init, std::cout, "[Main] initial joint angle (deg)");
    q_init *= M_PI/180.;
  } else {
    std::cout << "[Main] [ERROR] Failed to load YAML (without q_0). " << std::endl;
    return -1;
  }
  
  // Hardware or simulation (default)
  bool if_use_hw;   nh.param("if_use_hw", if_use_hw, false);  // from "demo_mpc.launch"
  if (if_use_hw) {
    /* ----------------------------- [Hardware] ----------------------------- */
    std::cout << "[Main] Starting hardware ... " << std::endl;

    // Check if the robot ip is set
    if (argc != 2) {
      std::cerr << "[Main] [ERROR] Enter <robot_ip>" << std::endl;
      return -1;
    }
    franka::Robot robot(argv[1]);  setDefaultBehavior(robot);

    // Set collision thresholds for contact testing
    int if_safe_contact;
    nh.param("if_safe_contact", if_safe_contact, 0);
    if (if_safe_contact) {
      std::cout << "[Main] [WARNING] Set HIGH collision thresholds! " << std::endl;
      setDefaultBehaviorHigh(robot);
    } 

    // Move to initial joint angle
    std::array<double, 7> q_goal{};
    Vec7<double>::Map(&q_goal[0], 7) = q_init;
    MotionGenerator motion_generator(0.5, q_goal);
    std::cout << "WARNING: This example will move the robot! "
              << "Please make sure to have the user stop button at hand!" << std::endl
              << "Press Enter to continue..." << std::endl;
    std::cin.ignore();
    robot.control(motion_generator);
    std::cout << "[Main] Finished moving to initial joint angle. " << std::endl;

    // Create the bridge
    hardwareROS hwbridge(nh, &robot);

    // Initialize and Run
    hwbridge.init();   sleep(1);
    hwbridge.run();

  } else {
    /* ---------------------------- [Simulation] ---------------------------- */
    std::cout << "[Main] Starting simulation ... " << std::endl;

    // Create the bridge
    simulationROS simBridge(nh);

    // Move to initial joint angle
    std::cout << "[Main] Moving to initial joint angle ... " << std::endl;
    ros::AsyncSpinner spinner(2);  spinner.start(); // for joint_callback()
    while (ros::ok()) {
      simBridge.setSimJoint(q_init, JointMode::Position);
      Vec7<double> q = simBridge.getJointPosition();
      if ( q_init.isApprox(q, 1e-3) ) break;        // 0.001 rad
    }
    spinner.stop();
    std::cout << "[Main] Finished moving to initial joint angle. " << std::endl;

    // Initialize and Run
    simBridge.init();  sleep(1);
    simBridge.run();
  }

  return 0;
}