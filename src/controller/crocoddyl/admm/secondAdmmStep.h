/*! 
 * @file secondAdmmStep.h
 * @brief Second step of ADMM-based MPC (kinematics)
 */

#ifndef ADMM_SECOND_A_H
#define ADMM_SECOND_A_H

#include "solverFunc.h"

template <typename T>
class secondAdmmStep {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  secondAdmmStep(robotModel& robot, T dt, int horizon);
  ~secondAdmmStep() {}

  bool initSecondStep(T sigma, const pinObstacles& obstacles);
  void updateParam(const Vec7<T>& q, const Vec7<T>& v);
  void runSecondStep(size_t iter, const DMat<T>& yMat, const DMat<T>& lamMat);

  const std::shared_ptr<collisionModel<T>>& getCollisionModel() const { return collisionModel_; }
  const std::vector<Vec14<T>>& get_result_x() const { return result_xVec_; }
  const std::vector<Vec7<T>>& get_result_u() const { return result_uVec_; }
  
  bool getIsObstacle() const { return isObstacle_; }
  const std::vector<T>& getDistance() const { return distList_; }

 private:
  void setCost_();
  void setInEqualityConstraint_();
  void setEqualityConstraint_();
  void setSolver_();

  robotModel robot_;

  // Constants
  T dtMPC;  int N, dim_x, dim_u;
  Vec7<T> xMax, xMin;  Vec7<T> uMax, uMin;
  T dMin1, dMin2;  int nPair, nLink;

  // Obstacle avoidance
  std::shared_ptr<collisionModel<T>> collisionModel_;
  bool isObstacle_ = false;

  /* ------------------------- CasADi ------------------------- */
  casadi::SX x_opts_, x0_ca_, x_consist_;
  casadi::SX obj_, g_;
  casadi::Slice all;
  casadi::Function solver_;

  casadi::SX dists_ca_, grads_ca_;  // avoidance

  /* ----------------------- Optimization ----------------------- */
  std::vector<T> x0_;
  std::vector<T> result_x_;
  std::vector<Vec14<T>> result_xVec_;
  std::vector<Vec7<T>> result_uVec_;
  std::vector<T> lbg_, ubg_, lbx_, ubx_;

  std::vector<T> distList_, gradList_;  // avoidance
  T sigma_;
};

#endif  // ADMM_SECOND_A_H
