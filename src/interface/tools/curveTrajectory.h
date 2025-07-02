/*! 
 * @file curveTrajectory.h
 * @brief Circle, Lemniscate of Bernoulli
 */

#ifndef CURVE_TRAJECTORY_H
#define CURVE_TRAJECTORY_H

#include "utilities/cppTypes.h"
#include <pinocchio/spatial/se3.hpp>
#include <ros/ros.h>

/*!
 * Time scaling factor (x, y)
 */
template <typename T>
std::pair<std::vector<T>, std::vector<T>> curveTimeScaling( T thetastart, T thetaend, T Tf, T dt, 
                                                            int type = 1, int method = 5) {
  int N = floor(Tf/dt) + 1;
  std::vector<T> x(N), y(N);
  T s, t;

  for (int i = 0; i < N; ++i) {
    if (method == 3)
      s = CubicTimeScaling(Tf, dt*i);
    else
      s = QuinticTimeScaling(Tf, dt*i);
    t = thetastart + s * (thetaend - thetastart);

    switch (type) {
      case 1:         // circle
        x[i] = cos(t);
        y[i] = sin(t);
        break;
      case 2:         // Lemniscate of Bernoulli
        x[i] = cos(t) * sin(t) / (pow(sin(t), 2) + 1);
        y[i] = cos(t) / (pow(sin(t), 2) + 1);
        break;
      default:
        throw std::runtime_error("[Curve] [ERROR] Unsupported curve scaling. Should be 1-2.");
    }
  }
  return {x, y};
}


/*!
 * A segment of trajectory
 */
template <typename T>
std::vector<SE3> curveTrajectory(ros::NodeHandle &nh, const Mat3<T>& R_init, T Tf, T dt, int curve_type) {
  std::vector<T> lxy, pxyz;    // size, origin position
  nh.getParam("lxy", lxy);  nh.getParam("pxyz", pxyz);

  std::pair<std::vector<T>, std::vector<T>> segment1, segment2;
  switch (curve_type) {
    case 1:     // circle
      segment1 = curveTimeScaling(0., M_PI, Tf/2., dt, 1);          // left -> right
      segment2 = curveTimeScaling(M_PI, 2.*M_PI, Tf/2., dt, 1);     // right -> left
      break;
    case 2:     // Lemniscate of Bernoulli
      segment1 = curveTimeScaling(M_PI, 2.*M_PI, Tf/2., dt, 2);     // left -> right
      segment2 = curveTimeScaling(2.*M_PI, 3.*M_PI, Tf/2., dt, 2);  // right -> left
      break;
    default:
      throw std::runtime_error("[Curve] [ERROR] Unsupported curve type. Should be 1-2.");
  }
  std::vector<T> x, y;
  x = segment1.first;   x.insert(x.end(), segment2.first.begin(), segment2.first.end());
  y = segment1.second;  y.insert(y.end(), segment2.second.begin(), segment2.second.end());

  SE3 pose;   pose.rotation() = R_init;  std::vector<SE3> traj;
  for (size_t i = 0; i < x.size(); ++i) {
    pose.translation() << pxyz[0]+ lxy[0]*x[i], pxyz[1]+ lxy[1]*y[i], pxyz[2];
    traj.push_back( pose );
  }
  return traj;
}


/*!
 * Multiple segments of trajectory
 */
template <typename T>
std::vector<SE3> curveTrajectoryList(ros::NodeHandle &nh, const SE3& SE3_init, T dt, int curve_type) {
  T t_0, t_lap, num_lap;      // intial time, lap time, number of laps
  nh.getParam("t_0", t_0);  nh.getParam("t_lap", t_lap);  nh.getParam("num_lap", num_lap);

  std::vector<SE3> trajList;
  for (int i = 0; i < num_lap; ++i) {
    // Circle, Lemniscate of Bernoulli
    auto traj = curveTrajectory(nh, SE3_init.rotation(), t_lap, dt, curve_type);

    // Trajectory to the starting point
    if (i == 0) {
      auto traj_init = CartesianTrajectory(SE3_init, traj[0], t_0, dt);
      trajList.insert(trajList.end(), traj_init.begin(), traj_init.end());
    }
    // Remove repeated points
    trajList.insert(trajList.end(), traj.begin()+1, traj.end());
  }
  return trajList;
}

#endif  // CURVE_TRAJECTORY_H
