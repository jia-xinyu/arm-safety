/*! 
 * @file safeTaskMPC.h
 * @brief Kin/Dyn-based Model Predictive Control (MPC) - [Planning]
 */

#ifndef SAFE_TASK_MPC_H
#define SAFE_TASK_MPC_H

#include "solverFunc.h"

namespace nlpSolver {

template <typename T>
class safeTaskMPC : public solverBase<T> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  safeTaskMPC(robotModel& robot, const solverConfig<T>& config, 
              const pinObstacles& obstacles, bool isDynModel = false);
  ~safeTaskMPC() {}

  bool initSolver() override;
  void updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) override;
  Vec7<T> runSolver() override;
  void updateResult(bool isLog = false) override;
              
  bool getDynModel() const { return isDynModel_; };

 private:
  void setCost_(const Vec6<T>& Qe, T Qs, T R, const Vec6<T>& Qef, T Qsf);
  void setInEqualityConstraint_();
  void setEqualityConstraint_();
  void setSolver_();

  // Constants
  T dtMPC;  int N, dim_x, dim_u;
  Vec14<T> xMax, xMin;  Vec7<T> uMax, uMin;
  T dMin1, dMin2;  int nPair, nLink;

  // Obstacle avoidance
  pinObstacles obstacles_;
  bool isObstacle_ = false;

  // Kinematics or dynamics
  bool isDynModel_ = false;

  // Replusion
  bool isReplusive_ = false;
  bool isFullPose_ = false;
  repForceData<T> repData_;

  /* ------------------------- CasADi ------------------------- */
  casadi::SX x0_ca_, J0_ca_, Vb_refs_;
  casadi::SX x_opts_, u_opts_;
  casadi::SX obj_, g_;
  casadi::Slice all;
  casadi::Function state_space_func_, solver_;

  casadi::SX x_eqs_, u_eqs_;  // linearization
  casadi::SX dists_ca_, grads_ca_;  // avoidance
  casadi::SX dampVec_ca_, gradMin_ca_, distMin_ca_, relax_ca_; // damping

  /* --------------------------- MPC --------------------------- */
  std::vector<T> x0_, J0_, Vb_trajs_;
  std::vector<T> x_inits_, u_inits_;
  std::vector<T> result_x_, result_u_;
  std::vector<T> lbg_, ubg_, lbx_, ubx_;

  std::vector<T> distList_, gradList_;  // avoidance
};

}  // namespace nlpSolver

#endif  // SAFE_TASK_MPC_H
