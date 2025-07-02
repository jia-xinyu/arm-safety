/*! 
 * @file robotParameter.h
 * @brief Robot commands and measurements
 */

#ifndef ROBOT_PARAMETER_H
#define ROBOT_PARAMETER_H

#include "utilities/cppTypes.h"
#include "utilities/pinTypes.h"

/*!
 * Joint command, joint data
 */
template <typename T>
struct jointParam {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Vec7<T> q = Vec7<T>::Zero();
  Vec7<T> v = Vec7<T>::Zero();
  Vec7<T> a = Vec7<T>::Zero();
  Vec7<T> tau = Vec7<T>::Zero();
};

/*!
 * Estimation, task-space states
 */
template <typename T>
struct robotParam {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Vec2<T> q_gripper = Vec2<T>::Zero();  // gripper position
  Vec7<T> tau_ext = Vec7<T>::Zero();    // estimated external torque
  Vec6<T> ee_wrench = Vec6<T>::Zero();  // FT sensor measurement in EE frame
};


/*!
 * Environment geometries
 */
template <typename T>
struct envGeometry {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  // Convert to Pinocchio format
  pinocchio::GeometryObject setPinObstalce() {
    std::shared_ptr<pinocchio::fcl::CollisionGeometry> geometry;
    switch (shape) {
      case 1:
        geometry = std::make_shared<pinocchio::fcl::Sphere>(size[0] / 2.);
        break;
      case 2:
        geometry = std::make_shared<pinocchio::fcl::Box>(size[0], size[1], size[2]);
        break;
      case 3:
        geometry = std::make_shared<pinocchio::fcl::Cylinder>(size[0]/2., size[2]);
        break;
    }
    SE3 placement(Mat3<T>::Identity(), oxyz);

    pinocchio::GeometryObject obstacle(name, 0, geometry, placement);
    return obstacle;
  }

  std::string name;  Vec3<T> size, oxyz;  Vec4<T> color;  int shape;
  int if_obs = 0;   // default not involved in control
  int if_dyn = 0;   // default static obstacle

  T tstart = 1e9;   // start time of dynamic obstacles
  Vec3<T> velocity = Vec3<T>::Zero();     // initially static
  Vec3<T> target = 100 * Vec3<T>::Ones(); // initially far away from the robot
};

template struct jointParam<double>;
template struct robotParam<double>;
template struct envGeometry<double>;

#endif  // ROBOT_PARAMETER_H
