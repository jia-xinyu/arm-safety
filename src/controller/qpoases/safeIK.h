/*! 
 * @file safeIK.h
 * @brief Collision-free inverse kinematics (IK) solver
 */

#ifndef SAFE_IK_H
#define SAFE_IK_H

#include "solverFunc.h"

namespace qpSolver {

template <typename T>
class safeIK : public solverBase<T> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  safeIK(robotModel& robot, const solverConfig<T>& config, const pinObstacles& obstacles);
  ~safeIK() {}

  bool initSolver() override;
  void updateParam(const SE3& SE3_ref, const Vec7<T>& q);
  void updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) override;
  Vec7<T> runSolver() override;
  void updateResult(bool isLog = false) override;

 private:
  void setCost_(const Vec6<T>& Qe, double lambda);
  void setInEqualityConstraint_();
  void setEqualityConstraint_();
  void setSolver_();

  // Constants
  T dtIK;  int dim_x;
  Vec7<T> qMax, qMin, vMax, vMin;
  T dMin;  int nPair, nLink;

  // Obstacle avoidance
  pinObstacles obstacles_;
  bool isObstacle_ = false;

  /* ------------------------- CasADi ------------------------- */
  casadi::SX q0_ca_, J0_ca_, Vb_ref_;
  casadi::SX x_opt_;
  casadi::SX obj_, g_;
  casadi::Slice all;
  casadi::Function solver_;

  casadi::SX dists_ca_, grads_ca_;  // avoidance

  /* --------------------------- IK --------------------------- */
  std::vector<T> q0_, J0_, Vb_;
  std::vector<T> lbg_, ubg_, lbx_, ubx_;

  std::vector<T> distList_, gradList_;  // avoidance
  Vec7<T> qData_, qDes_, vDes_;
};

}  // namespace qpSolver

#endif  // SAFE_IK_H
