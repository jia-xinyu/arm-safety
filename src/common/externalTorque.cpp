/*! 
 * @file externalTorque.cpp
 * @brief Estimation of external torques and collied links
 */

#include "externalTorque.h"
#include "utilities/utilities_print.h"

/*!
 * Estimate external torques via USDE
 * @param tau_des : last torque command
 * @param q, v : joint measurements
 * @param Fr : external wrench on the end-effector
 * @return : new estimation (before threshold)
 */
template <typename T>
Vec7<T> externalTorque<T>::collisionDetection(const Vec7<T>& tau_des, 
                                              const Vec7<T>& q, 
                                              const Vec7<T>& v, 
                                              const Vec6<T>& Fr) {
  // Unknown system dynamics estimator (USDE), dP + H = tau + tau_c
  Vec7<T> P = robot_.inertiaMatrix(q) * v;
  Vec7<T> H = - robot_.coriolisMatrix(q, v).transpose() * v + robot_.gravityVector(q);

  static Vec7<T> P_filter = Vec7<T>::Zero();
  static Vec7<T> H_filter = Vec7<T>::Zero();
  static Vec7<T> tau_filter = Vec7<T>::Zero();

  // Filter operations: k * Xd_filter + X_filter = X, X_filter(0) = 0
  const T k = 1. / k_filter_;
  P_filter += (P - P_filter)/k * dt_;
  H_filter += (H - H_filter)/k * dt_;
  tau_filter += (tau_des - tau_filter)/k * dt_;

  return (P - P_filter)/k + H_filter - tau_filter;
}


/*!
 * Isolate collision torques
 * @param residual : estimated external torques
 * @param ifPrint : if print info (default is false)
 * @return valid_count : collision flag
 * @return index : index of collied link (0-6)
 * @return : collision torques (after threshold)
 */
template <typename T>
Vec7<T> externalTorque<T>::collisionIsolation(const Vec7<T>& residual, 
                                              int& valid_count, 
                                              int& index, 
                                              bool ifPrint) {
  // Reset
  Vec7<T> tau_ext = Vec7<T>::Zero();
  Vec7<int> isCollision = Vec7<int>::Zero();
  valid_count = 0;
  index = -1;

  // [1] If over threshold
  for (int i = 0; i < 7; ++i) {
    if (abs(residual[i]) > threshold_[i]) {
      tau_ext[i] = residual[i];
      isCollision[i] = true;
      valid_count += 1;
    }
  }

  // [2] Find the collided link => {*,*,*,0,0,0,0}
  if (valid_count) {
    for (int i = 0; i < 7; ++i) {
      if (isCollision[i]) index = i;
    }
    // Print results (NOT recommended for real-time contol on hardware)
    if (ifPrint) {
      std::cout << "[Contact] Unexpected contact occurs at joint (1-7) = [" 
                << index + 1 << "]"<< std::endl;
    }
  }
  // pretty_print(residual, std::cout, "Estimated result (N.m):");
  // pretty_print(tau_ext, std::cout, "External torque (N.m):");

  return tau_ext;
}


/*!
 * Estimate contact forces
 * @param index : index of the collied link (0-6)
 * @param tau_ext : external torque
 * @param q : joint position
 * @return : estimation of the contact force (3x1)
 */
template <typename T>
Vec3<T> externalTorque<T>::getContactForce( int index, 
                                            const Vec7<T>& tau_ext, 
                                            const Vec7<T>& q) {
  // Reset
  DMat<T> Jc = DMat<T>::Zero(3, 7);  Vec3<T> force = Vec3<T>::Zero();

  if (index > -1) {
    // Contact Jacobian (3x7)
    Jc.block(0,0,3,index+1) = robot_.computeJacobianLocal(q).block(0,0,3,index+1);
    
    // Contact force (3x1), same as in 'lowController.cpp'
    force = pseudoInverse<T>(Jc).transpose() * tau_ext;
  }
  return force;
}


template class externalTorque<double>;
