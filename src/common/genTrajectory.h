/*! 
 * @file genTrajectory.h
 * @brief Trajectory generation
 * 
 * This file is based on ModernRoboticsCpp "modern_robotics.cpp".
 * https://github.com/Le0nX/ModernRoboticsCpp.git
 * 
 * Modifications may have been made.
 */

#include "utilities/cppTypes.h"
#include <pinocchio/spatial/se3.hpp>
#include <pinocchio/spatial/explog.hpp>

/*!
 * Compute s(t) for a cubic time scaling
 */
template <typename T>
T CubicTimeScaling(T Tf, T t) {
  T timeratio = 1.0*t / Tf;
  T st = 3 * pow(timeratio, 2) - 2 * pow(timeratio, 3);
  return st;
}


/*!
 * Compute s(t) for a quintic time scaling
 */
template <typename T>
T QuinticTimeScaling(T Tf, T t) {
  T timeratio = 1.0*t / Tf;
  T st = 10 * pow(timeratio, 3) - 15 * pow(timeratio, 4) + 6 * pow(timeratio, 5);
  return st;
}


/*!
 * A straight trajectory in joint space (7x1)
 */
template <typename T, typename Type>
std::vector<Type> JointTrajectory(const Type& thetastart, 
                                  const Type& thetaend, 
                                  T Tf, T dt, int method = 5) {
  // T dt = Tf / (N - 1);
  int N = floor(Tf/dt) + 1;
  std::vector<Type> traj(N);
  T st;
  for (int i = 0; i < N; ++i) {
    if (method == 3)
      st = CubicTimeScaling(Tf, dt*i);
    else
      st = QuinticTimeScaling(Tf, dt*i);
    traj.at(i) = st * thetaend + (1 - st)*thetastart;
  }
  return traj;
}


/*!
 * A straight trajectory in task space SE(3)
 */
template <typename T>
std::vector<SE3> CartesianTrajectory( const SE3& Xstart, 
                                      const SE3& Xend, 
                                      T Tf, T dt, int method = 5) {
  // T dt = Tf / (N - 1);
  int N = floor(Tf/dt) + 1;
  std::vector<SE3> traj(N);
  Mat3<T> Rstart = Xstart.rotation();
  Vec3<T> pstart = Xstart.translation();
  Mat3<T> Rend = Xend.rotation();
  Vec3<T> pend = Xend.translation();
  T st;
  for (int i = 0; i < N; ++i) {
    if (method == 3)
      st = CubicTimeScaling(Tf, dt*i);
    else
      st = QuinticTimeScaling(Tf, dt*i);
    Mat3<T> Ri = Rstart * pinocchio::exp3(pinocchio::log3(Rstart.transpose() * Rend)*st);
    Vec3<T> pi = st*pend + (1 - st)*pstart;
    traj.at(i) = SE3(Ri, pi);
  }
  return traj;
}


/*!
 * Multiple segments of trajectory (Type = joint angle / EE position / EE pose)
 */
template <typename T, typename Type>
std::vector<Type> TrajectoryList(const std::vector<Type>& points, const std::vector<T>& Tfs, T dt) {
  if (points.size() != Tfs.size() + 1) {
    throw std::runtime_error("[Trajectory] [ERROR] Unmatched trajectory.");
  }
  size_t num = Tfs.size();  // number of segments
  std::vector<Type> trajList;
  trajList.push_back(points[0]);  // initial point

  std::vector<Type> traj;
  for (size_t i = 0; i < num; ++i) {
    if constexpr (std::is_same<Type, SE3>::value) {
      traj = CartesianTrajectory(points[i], points[i+1], Tfs[i], dt);
    } else {
      traj = JointTrajectory(points[i], points[i+1], Tfs[i], dt);
    }
    trajList.insert(trajList.end(), traj.begin() + 1, traj.end());  // remove repeated points
  }

  std::cout << "[Trajectory] Num of control points = [" << points.size()
            << "], segments = [" << Tfs.size()
            << "], all points = [" << trajList.size() << "]." << std::endl;
  return trajList;
}
