/*! 
 * @file simulationROS.h
 * @brief Interface of Gazebo simulation 
 */

#ifndef NUS_GAZEBO_ROS_H
#define NUS_GAZEBO_ROS_H

#include "commonBridge.h"

// Thread
#include <thread>

// ROS
#include <franka_core_msgs/JointCommand.h>
#include <sensor_msgs/JointState.h>
#include <franka_core_msgs/EndPointState.h>
#include <franka_core_msgs/RobotState.h>

class simulationROS : public commonBridge {
 public:
  simulationROS(ros::NodeHandle &nh);
  ~simulationROS() {}

  void initRosInterface();
  void init();
  void run();

  // Command & State
  bool setSimJoint(const Vec7<double>& command, const JointMode& mode = JointMode::Torque);
  const Vec7<double>& getJointPosition() const { return jointData_.q; }

 private:
  void logController();
  void moveObstacle();
  void runMPC();
  void runLowCtrl();

  /* --------------------- Thread --------------------- */
  std::atomic<bool> control_execute;

  std::unique_ptr<std::thread> log_thread_;
  std::unique_ptr<std::thread> obs_thread_;
  std::unique_ptr<std::thread> mpc_thread_;
  std::unique_ptr<std::thread> low_thread_;

  /* ----------------------- ROS ----------------------- */
  // Topics (use "panda_simulator" rather than "franka_ros/franka_gazebo" )
  ros::Publisher pub_joint_;
  ros::Subscriber sub_joint_;
  ros::Subscriber sub_robot_;
  
  franka_core_msgs::JointCommand joint_cmd_msg_;

  const std::string joint_names_[7] = {"panda_joint1","panda_joint2","panda_joint3",
                          "panda_joint4","panda_joint5","panda_joint6","panda_joint7"};
  const std::string gripper_names_[2] = {"panda_finger_joint1","panda_finger_joint2"};
  
  // State: callback function
  void joint_callback(const sensor_msgs::JointState& msg);
  void robot_callback(const franka_core_msgs::RobotState& msg);
};

#endif  // NUS_GAZEBO_ROS_H
