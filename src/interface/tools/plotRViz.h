/*! 
 * @file plotRViz.h
 * @brief Plot states in RViz
 */

#ifndef PLOT_RVIZ_H
#define PLOT_RVIZ_H

#include "utilities/cppTypes.h"
#include "robotParameter.h"   // envGeometry

// ROS
#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/Point.h>

#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PointStamped.h>

class plotRViz {
 public:
  plotRViz(ros::NodeHandle &nh);
  ~plotRViz() {}

  bool plotGeometry(const envGeometry<double>& geometry);
  bool plotGeometryGroup(const std::vector<envGeometry<double>>& geometries);
  bool plotFrames(const Mat4<double>& Tmat);
  bool plotLines(const std::vector<Vec3<double>>& p1, const std::vector<Vec3<double>>& p2);
  bool plotRepForce(const Vec3<double>& point, const Vec3<double>& force);
  bool plotExtForce(const Vec3<double>& point, const Vec3<double>& force);
  bool plotTarget(const std::vector<Vec3<double>>& path);
  bool plotPredict(const std::vector<Vec3<double>>& path);
  bool plotActual(const Vec3<double>& point);
  bool plotPoint(const Vec3<double>& point);

 private:
  ros::NodeHandle nh_;
  ros::Publisher  pub_obs_, pub_obs_group_,
                  pub_pose_, pub_dist_,
                  pub_rep_force_, pub_ext_force_, 
                  pub_target_, pub_predict_, pub_actual_, pub_contact_;
  
  // Historical frames
  visualization_msgs::Marker ee_pose_;

  // Historical points => path
  nav_msgs::Path target_path_, predict_path_, actual_path_;
};

#endif  // PLOT_RVIZ_H
