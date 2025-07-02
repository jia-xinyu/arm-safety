/*! 
 * @file plotRViz.cpp
 * @brief Plot states in RViz
 */

#include "plotRViz.h"   // sgn()

/*!
 * Constructor
 */
plotRViz::plotRViz(ros::NodeHandle &nh) : nh_(nh){
  // ROS publisher
  pub_obs_ = nh_.advertise<visualization_msgs::Marker>("obstacle", 1, true);
  pub_obs_group_ = nh_.advertise<visualization_msgs::MarkerArray>("obstacle_group", 1, true);
  pub_pose_ = nh_.advertise<visualization_msgs::Marker>("end_effector_pose", 1, true);
  pub_dist_ = nh_.advertise<visualization_msgs::Marker>("collision_distances", 1, true);
  pub_rep_force_ = nh_.advertise<visualization_msgs::Marker>("replusive_force", 1, true);
  pub_ext_force_ = nh_.advertise<visualization_msgs::Marker>("external_force", 1, true);
  pub_target_ = nh_.advertise<nav_msgs::Path>("target_trajectory", 1, true);
  pub_predict_ = nh_.advertise<nav_msgs::Path>("predict_trajectory", 1, true);
  pub_actual_ = nh_.advertise<nav_msgs::Path>("actual_trajectory", 1, true);
  pub_contact_ = nh_.advertise<geometry_msgs::PointStamped>("contact_point", 1, true);
  
  std::cout << "[PlotToRViz] Loaded RViz topics. " << std::endl;
}


/*!
 * Plot geometry (obstacle)
 * @param geometry : shape, size, placement, color
 */
bool plotRViz::plotGeometry(const envGeometry<double>& geometry){
  visualization_msgs::Marker obstacle;

  obstacle.header.frame_id = "panda_link0";
  obstacle.header.stamp = ros::Time::now();
  switch (geometry.shape) {
    case 1:
      obstacle.type = visualization_msgs::Marker::SPHERE;
      break;
    case 2:
      obstacle.type = visualization_msgs::Marker::CUBE;
      break;
    case 3:
      obstacle.type = visualization_msgs::Marker::CYLINDER;
      break;
  }
  obstacle.action = visualization_msgs::Marker::ADD;
  obstacle.pose.orientation.w = 1.0;

  obstacle.scale.x = geometry.size[0];  // size
  obstacle.scale.y = geometry.size[1];
  obstacle.scale.z = geometry.size[2];

  obstacle.pose.position.x = geometry.oxyz[0];
  obstacle.pose.position.y = geometry.oxyz[1];
  obstacle.pose.position.z = geometry.oxyz[2];

  obstacle.color.a = geometry.color[0]; // transpency
  obstacle.color.r = geometry.color[1];
  obstacle.color.g = geometry.color[2];
  obstacle.color.b = geometry.color[3]; // blue
  obstacle.lifetime = ros::Duration();  // not automatically delete 

  pub_obs_.publish(obstacle);
  return true;
}


/*!
 * Plot a group of geometry (obstacles)
 * @param geometries : shapes, sizes, placements, colors
 */
bool plotRViz::plotGeometryGroup(const std::vector<envGeometry<double>>& geometries) {
  visualization_msgs::Marker obstacle;
  visualization_msgs::MarkerArray obstacle_group;

  obstacle.header.frame_id = "panda_link0";
  obstacle.header.stamp = ros::Time::now();
  obstacle.action = visualization_msgs::Marker::ADD;
  obstacle.pose.orientation.w = 1.0;
  obstacle.lifetime = ros::Duration();  // not automatically delete 

  for (size_t i = 0; i < geometries.size(); ++i) {
    obstacle.id = i;
    switch (geometries.at(i).shape) {
      case 1:
        obstacle.type = visualization_msgs::Marker::SPHERE;
        break;
      case 2:
        obstacle.type = visualization_msgs::Marker::CUBE;
        break;
      case 3:
        obstacle.type = visualization_msgs::Marker::CYLINDER;
        break;
    }

    obstacle.scale.x = geometries.at(i).size[0];  // size
    obstacle.scale.y = geometries.at(i).size[1];
    obstacle.scale.z = geometries.at(i).size[2];

    obstacle.pose.position.x = geometries.at(i).oxyz[0];
    obstacle.pose.position.y = geometries.at(i).oxyz[1];
    obstacle.pose.position.z = geometries.at(i).oxyz[2];

    obstacle.color.a = geometries.at(i).color[0]; // transpency
    obstacle.color.r = geometries.at(i).color[1];
    obstacle.color.g = geometries.at(i).color[2];
    obstacle.color.b = geometries.at(i).color[3]; // blue

    obstacle_group.markers.push_back(obstacle);
  }

  pub_obs_group_.publish(obstacle_group);
  return true;
}


/*!
 * Plot 6D pose (historical EE frame)
 * @param Tmat : EE pose
 */
bool plotRViz::plotFrames(const Mat4<double>& Tmat) {
  
  ee_pose_.header.frame_id = "panda_link0";
  ee_pose_.header.stamp = ros::Time::now();
  ee_pose_.type = visualization_msgs::Marker::LINE_LIST;
  ee_pose_.action = visualization_msgs::Marker::ADD;
  ee_pose_.pose.orientation.w = 1.0;
  ee_pose_.scale.x = 0.01;  // width

  // ee_pose_.points.clear();
  geometry_msgs::Point point1, point2;
  for (size_t i = 0; i < 3; ++i) {
    point1.x = Tmat(0, 3);
    point1.y = Tmat(1, 3);
    point1.z = Tmat(2, 3);

    // X-Y-Z
    Vec4<double> p_axis(0., 0., 0., 1.);
    p_axis[i] = 0.1;  // axis length

    Vec4<double> p_end = Tmat * p_axis;
    point2.x = p_end[0];
    point2.y = p_end[1];
    point2.z = p_end[2];

    ee_pose_.points.push_back(point1);
    ee_pose_.points.push_back(point2);
  }

  // Color
  ee_pose_.colors.resize(ee_pose_.points.size(), std_msgs::ColorRGBA());
  static int iter(0);
  for (size_t i = 0; i < ee_pose_.colors.size(); ++i) {
    ee_pose_.colors[i].a = 1.0;
  }
  ee_pose_.colors[6*iter+ 0].r = 1.0;  // X - red
  ee_pose_.colors[6*iter+ 1].r = 1.0;
  ee_pose_.colors[6*iter+ 2].g = 1.0;  // Y - green
  ee_pose_.colors[6*iter+ 3].g = 1.0;
  ee_pose_.colors[6*iter+ 4].b = 1.0;  // Z - blue
  ee_pose_.colors[6*iter+ 5].b = 1.0;
  iter++;
  ee_pose_.lifetime = ros::Duration();

  pub_pose_.publish(ee_pose_);
  return true;
}


/*!
 * Plot poin-to-point lines (obstacle distances, ...)
 * @param point1 : start points
 * @param point2 : end points
 */
bool plotRViz::plotLines( const std::vector<Vec3<double>>& p1, 
                          const std::vector<Vec3<double>>& p2) {
  assert(p1.size() == p2.size());
  
  visualization_msgs::Marker distances;
  distances.header.frame_id = "panda_link0";
  distances.header.stamp = ros::Time::now();
  distances.type = visualization_msgs::Marker::LINE_LIST;  // not LINE_STRIP
  distances.action = visualization_msgs::Marker::ADD;
  distances.pose.orientation.w = 1.0;
  distances.scale.x = 0.005;  // width

  geometry_msgs::Point point1, point2;
  for (size_t i = 0; i < p1.size(); ++i) {
    point1.x = p1.at(i)[0];
    point1.y = p1.at(i)[1];
    point1.z = p1.at(i)[2];

    point2.x = p2.at(i)[0];
    point2.y = p2.at(i)[1];
    point2.z = p2.at(i)[2];

    distances.points.push_back(point1);
    distances.points.push_back(point2);
  }

  distances.color.a = 1.0;  // transpency
  distances.color.r = 0.0;
  distances.color.g = 1.0;  // green
  distances.color.b = 0.0;
  distances.lifetime = ros::Duration();

  pub_dist_.publish(distances);
  return true;
}


/*!
 * Plot an arrow (external force, ...)
 * @param point, force : in world frame (3x1)
 */
bool plotRViz::plotExtForce(const Vec3<double>& point, const Vec3<double>& force) {
  
  visualization_msgs::Marker arrow;
  arrow.header.frame_id = "panda_link0";
  arrow.header.stamp = ros::Time::now();
  arrow.type = visualization_msgs::Marker::ARROW;
  arrow.action = visualization_msgs::Marker::ADD;
  arrow.pose.orientation.w = 1.0;

  // Set the arrow direction
  geometry_msgs::Point point1, point2;
  const double length = 0.3;        // total length
  point1.x = point[0] - sgn(force[0]) * length;
  point1.y = point[1] - sgn(force[1]) * length;
  point1.z = point[2] - sgn(force[2]) * length;

  point2.x = point[0];
  point2.y = point[1];
  point2.z = point[2];

  arrow.points.push_back(point1);   // start point
  arrow.points.push_back(point2);   // end point

  // Set the scale of the arrow
  arrow.scale.x = 0.05; // diameter of the shaft
  arrow.scale.y = 0.10; // diameter of the head
  arrow.scale.z = 0.10; // length of the arrow

  // Set the color
  arrow.color.a = 1.0;  // transpency
  arrow.color.r = 1.0;  // red
  arrow.color.g = 0.0;
  arrow.color.b = 0.0;
  arrow.lifetime = ros::Duration();  // not automatically delete 

  pub_ext_force_.publish(arrow);
  return true;
}

bool plotRViz::plotRepForce(const Vec3<double>& point, const Vec3<double>& force) {
  
  visualization_msgs::Marker arrow;
  arrow.header.frame_id = "panda_link0";
  arrow.header.stamp = ros::Time::now();
  arrow.type = visualization_msgs::Marker::ARROW;
  arrow.action = visualization_msgs::Marker::ADD;
  arrow.pose.orientation.w = 1.0;

  // Set the arrow direction
  geometry_msgs::Point point1, point2;
  point1.x = point[0] - force[0];
  point1.y = point[1] - force[1];
  point1.z = point[2] - force[2];

  point2.x = point[0];
  point2.y = point[1];
  point2.z = point[2];

  arrow.points.push_back(point1);   // start point
  arrow.points.push_back(point2);   // end point

  // Set the scale of the arrow
  arrow.scale.x = 0.01; // diameter of the shaft
  arrow.scale.y = 0.03; // diameter of the head
  arrow.scale.z = 0.02; // length of the arrow

  // Set the color
  arrow.color.a = 1.0;  // transpency
  arrow.color.r = 0.0;
  arrow.color.g = 0.0;
  arrow.color.b = 1.0;  // blue
  arrow.lifetime = ros::Duration();  // not automatically delete 

  pub_rep_force_.publish(arrow);
  return true;
}


/*!
 * Plot a target path (call once)
 * @param path : a vector of points
 */
bool plotRViz::plotTarget(const std::vector<Vec3<double>>& path) {
  target_path_.header.frame_id = "panda_link0";
  target_path_.header.stamp = ros::Time::now();

  geometry_msgs::PoseStamped path_stamped;
  path_stamped.header.frame_id = "panda_link0";
  path_stamped.header.stamp = ros::Time::now();
  for (size_t i = 0; i < path.size(); ++i) {
    path_stamped.pose.position.x = path.at(i)[0];
    path_stamped.pose.position.y = path.at(i)[1];
    path_stamped.pose.position.z = path.at(i)[2];

    target_path_.poses.push_back(path_stamped);
  }

  pub_target_.publish(target_path_);
  return true;
}


/*!
 * Plot a predicted path (call in loop)
 * @param path : a vector of points
 */
bool plotRViz::plotPredict(const std::vector<Vec3<double>>& path) {
  predict_path_.header.frame_id = "panda_link0";
  predict_path_.header.stamp = ros::Time::now();
  predict_path_.poses.clear();

  geometry_msgs::PoseStamped path_stamped;
  path_stamped.header.frame_id = "panda_link0";
  path_stamped.header.stamp = ros::Time::now();
  for (size_t i = 0; i < path.size(); ++i) {
    path_stamped.pose.position.x = path.at(i)[0];
    path_stamped.pose.position.y = path.at(i)[1];
    path_stamped.pose.position.z = path.at(i)[2];

    predict_path_.poses.push_back(path_stamped);
  }

  pub_predict_.publish(predict_path_);
  return true;
}


/*!
 * Plot an actual path (call in loop)
 * @param point : path point
 */
bool plotRViz::plotActual(const Vec3<double>& point) {
  actual_path_.header.frame_id = "panda_link0";
  actual_path_.header.stamp = ros::Time::now();

  geometry_msgs::PoseStamped path_stamped;
  path_stamped.header.frame_id = "panda_link0";
  path_stamped.header.stamp = ros::Time::now();
  path_stamped.pose.position.x = point[0];
  path_stamped.pose.position.y = point[1];
  path_stamped.pose.position.z = point[2];

  actual_path_.poses.push_back(path_stamped);

  pub_actual_.publish(actual_path_);
  return true;
}


/*!
 * Plot a point
 * @param point : contact point, ...
 */
bool plotRViz::plotPoint(const Vec3<double>& point) {
  geometry_msgs::PointStamped target_stamped;

  target_stamped.header.frame_id = "panda_link0";
  target_stamped.header.stamp = ros::Time::now();

  target_stamped.point.x = point[0];
  target_stamped.point.y = point[1];
  target_stamped.point.z = point[2];

  pub_contact_.publish(target_stamped);
  return true;
}
