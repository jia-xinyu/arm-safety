/*! 
 * @file moveGazebo.h
 * @brief Move models or apply forces in Gazebo
 */

#ifndef MOVE_GAZEBO_H
#define MOVE_GAZEBO_H

#include "utilities/cppTypes.h"

// ROS
#include <ros/ros.h>
#include <gazebo_msgs/SetModelState.h>
#include <gazebo_msgs/ApplyBodyWrench.h>

class moveGazebo {
 public:
  moveGazebo(ros::NodeHandle &nh);
  ~moveGazebo() {}

  bool moveModel(const std::string& name, const Vec3<double>& position);
  bool applyWrench(const std::string& name, const Vec3<double>& force, const Vec3<double>& position, double time);

 private:
  ros::NodeHandle nh_;
  ros::ServiceClient client_obstacle_;
  ros::ServiceClient client_wrench_;
};

#endif  // MOVE_GAZEBO_H
