/*! 
 * @file parseEnvParam.h
 * @brief Get variables from ROS parameters
 */

#ifndef PARSE_ENV_PARAM_H
#define PARSE_ENV_PARAM_H

#include <ros/ros.h>
#include "robotModel.h"
#include "robotParameter.h"   // envGeometry
#include "utilities/utilities_print.h"

/*!
 * Get constants from ROS param
 */
template <typename T>
struct parseEnvParam {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  void parseROSParam(ros::NodeHandle& nh, robotModel& robot) {

    /* ---------------- Motion trajectory ---------------- */
    std::vector<T> q_0(7);   nh.getParam("q_0", q_0);
    q_init = Vec7<T>::Map(q_0.data(), 7);
    qDesList.push_back( q_init * M_PI/180. );   // q_0

    static int iter(1);
    while (ros::ok()) {
      if ( !( nh.hasParam("q_"+std::to_string(iter)) && 
              nh.hasParam("t_"+std::to_string(iter)) ))   break;

      // Desired joint angle & Time
      std::vector<T> jpos(7);  T time;

      nh.getParam("q_"+std::to_string(iter), jpos);
      nh.getParam("t_"+std::to_string(iter), time);

      Vec7<T> q_des = Vec7<T>::Map(jpos.data(), 7);
      qDesList.push_back( q_des * M_PI/180. );  // q_1, q_2, ...
      timeList.push_back( time );               // t_1, t_2, ...

      iter++;
    }
    // Initial joint configuration (rad)
    q_init = qDesList.front();

    // Desired points => Reference trajectory
    for (size_t i = 0; i < qDesList.size(); ++i) {
      auto eeSE3 = robot.forwardKinematics(qDesList[i]);
      SE3List.push_back( eeSE3 );
      posList.push_back( eeSE3.translation() );
      pretty_print(posList[i], std::cout, "[Parameter] point ["+std::to_string(i)+"] position (m) =");
    }


    /* ------------------- Obstacles ------------------- */
    iter = 1;  // reset
    while (ros::ok()) {
      if ( !( nh.hasParam("name_"+std::to_string(iter)) && 
              nh.hasParam("size_"+std::to_string(iter)) &&
              nh.hasParam("oxyz_"+std::to_string(iter)) &&
              nh.hasParam("color_"+std::to_string(iter)) &&
              nh.hasParam("shape_"+std::to_string(iter)) ))   break;

      // Geometry
      envGeometry<T> envGeom;
      std::string name; std::vector<T> size_vec(3), oxyz_vec(3), color_vec(4);

      nh.getParam("name_"+std::to_string(iter), envGeom.name);
      nh.getParam("size_"+std::to_string(iter), size_vec);
      nh.getParam("oxyz_"+std::to_string(iter), oxyz_vec);
      nh.getParam("color_"+std::to_string(iter), color_vec);
      nh.getParam("shape_"+std::to_string(iter), envGeom.shape);

      envGeom.size = Vec3<T>::Map(size_vec.data(), 3);
      envGeom.oxyz = Vec3<T>::Map(oxyz_vec.data(), 3);
      envGeom.color = Vec4<T>::Map(color_vec.data(), 4);

      // Geometry attributes
      std::vector<T> velocity(3), target(3);
      
      nh.param("if_obs_"+std::to_string(iter), envGeom.if_obs, 0);  // default not involved in control
      nh.param("if_dyn_"+std::to_string(iter), envGeom.if_dyn, 0);  // default static obstacle
      nh.param("tstart_"+std::to_string(iter), envGeom.tstart, 1e9);// start time of dynamic obstacles
      nh.param("velocity_"+std::to_string(iter), velocity, {0., 0., 0.});
      nh.param("target_"+std::to_string(iter), target, {100., 100., 100.});

      if (envGeom.if_obs) if_env_obs = 1;
      if (envGeom.if_obs && envGeom.if_dyn) if_dyn_obs = 1;
      envGeom.velocity = Vec3<T>::Map(velocity.data(), 3);
      envGeom.target = Vec3<T>::Map(target.data(), 3);
      
      geometries.push_back( envGeom );
      iter++;
    }

    if (!if_env_obs) {
      if_dyn_obs = 0;   // if no ostacle, reset if_dyn_obs to 0
      std::cout << "[Parameter] Ostacle is NOT found. " << std::endl; 
    }
  }

  Vec7<T> q_init; 

  std::vector<Vec7<T>> qDesList;  std::vector<T> timeList;
  std::vector<SE3> SE3List;       std::vector<Vec3<T>> posList;

  std::vector<envGeometry<T>> geometries;  // all geometries
  int if_env_obs = 0;  // default no obstacle in the env
  int if_dyn_obs = 0;  // default no static obstacle
};

template struct parseEnvParam<double>;

#endif  // PARSE_ENV_PARAM_H
