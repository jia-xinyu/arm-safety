/*! 
 * @file externalTorque.h
 * @brief Estimation of external torques and collied links
 */

#ifndef EXTERNAL_TORQUE_H
#define EXTERNAL_TORQUE_H

#include "robotModel.h"

/*!
 * Collision detection, Collision isolation
 */
template <typename T>
class externalTorque {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  externalTorque(robotModel& robot, T dt, T k_filter, const Vec7<T>& threshold)
    : robot_(robot), dt_(dt), k_filter_(k_filter), threshold_(threshold) {}
  ~externalTorque() {}
  
  Vec7<T> collisionDetection( const Vec7<T>& tau_des, 
                              const Vec7<T>& q, 
                              const Vec7<T>& v, 
                              const Vec6<T>& Fr = Vec6<T>::Zero());

  Vec7<T> collisionIsolation( const Vec7<T>& residual, 
                              int& valid_count, 
                              int& index, 
                              bool ifPrint = false);

  Vec3<T> getContactForce(int index, const Vec7<T>& tau_ext, const Vec7<T>& q);

 private:
  robotModel robot_;
  T dt_, k_filter_;
  Vec7<T> threshold_;
};

#endif  // EXTERNAL_TORQUE_H
