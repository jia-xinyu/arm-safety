/*! 
 * @file moveGazebo.cpp
 * @brief Move models or apply forces in Gazebo
 */

#include "moveGazebo.h"

/*!
 * Constructor
 */
moveGazebo::moveGazebo(ros::NodeHandle &nh) : nh_(nh){
  // ROS client
  client_obstacle_ = nh_.serviceClient<gazebo_msgs::SetModelState>("/gazebo/set_model_state");
  client_wrench_ = nh_.serviceClient<gazebo_msgs::ApplyBodyWrench>("/gazebo/apply_body_wrench");
  
  std::cout << "[moveGazebo] Loaded Gazebo services." << std::endl;
}


/*!
 * Move an object in Gazebo
 * @param position : (world frame)
 */
bool moveGazebo::moveModel(const std::string& name, const Vec3<double>& position) {
  gazebo_msgs::SetModelState model_state_srv;
  gazebo_msgs::ModelState model_state;

  model_state.model_name = name;
  model_state.reference_frame = "world";

  model_state.pose.orientation.w = 1.;
  model_state.pose.position.x = position[0];
  model_state.pose.position.y = position[1];
  model_state.pose.position.z = position[2];

  model_state_srv.request.model_state = model_state;
  client_obstacle_.call(model_state_srv);   // request sent

  return client_obstacle_.exists();  // request processed
}


/*!
 * Apply force on the robot link
 * @param force, position : (world frame)
 */
bool moveGazebo::applyWrench(const std::string& name, const Vec3<double>& force, const Vec3<double>& position, double time) {
  gazebo_msgs::ApplyBodyWrench wrench_srv;

  wrench_srv.request.body_name = name;
  wrench_srv.request.reference_frame = "world";   // apply the force in world frame
  wrench_srv.request.duration = ros::Duration(time);
  wrench_srv.request.reference_point.x = position[0];
  wrench_srv.request.reference_point.y = position[1];
  wrench_srv.request.reference_point.z = position[2];

  wrench_srv.request.wrench.force.x = force[0];
  wrench_srv.request.wrench.force.y = force[1];   // force along y-axis
  wrench_srv.request.wrench.force.z = force[2];

  client_wrench_.call(wrench_srv);   // request sent

  return client_wrench_.exists();    // request processed
}
