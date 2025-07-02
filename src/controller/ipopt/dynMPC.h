/*! 
 * @file dynMPC.h
 * @brief Dynamics-based Model Predictive Control (MPC) - [Tracking]
 */

#ifndef DYN_MPC_H
#define DYN_MPC_H

#include "solverFunc.h"

namespace nlpSolver {

template <typename T>
class dynMPC : public solverBase<T> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  dynMPC(robotModel& robot, const solverConfig<T>& config, bool isJointSpace = false);
  ~dynMPC() {}

  bool initSolver() override;
  void updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) override;
  Vec7<T> runSolver() override;
  void updateResult(bool isLog = false) override;

  // Only for joint space
  void setJointTraj(const std::vector<Vec7<T>>& ref);

 private:
  void setCost_(T Q, T Qs, T R, T Qf, T Qsf);
  void setCost_(const Vec6<T>& Qe, T Qs, T R, const Vec6<T>& Qef, T Qsf);
  void setInEqualityConstraint_();
  void setEqualityConstraint_();
  void setSolver_();

  // Constants
  T dtMPC;  int N, dim_x, dim_u;
  Vec14<T> xMax, xMin;  Vec7<T> uMax, uMin;
  bool isLinearized_ = true;
  
  // Joint space or EE space
  bool isJointSpace_ = false;

  /* ------------------------- CasADi ------------------------- */
  casadi::SX x0_ca_, x_refs_, J0_ca_, Vb_refs_;
  casadi::SX x_opts_, u_opts_;
  casadi::SX obj_, g_;
  casadi::Slice all;
  casadi::Function state_space_func_, solver_;

  casadi::SX x_eqs_, u_eqs_;  // linearization

  /* --------------------------- MPC --------------------------- */
  std::vector<T> x0_, xref_trajs_, J0_, Vb_trajs_;
  std::vector<T> x_inits_, u_inits_;
  std::vector<T> result_x_, result_u_;
  std::vector<T> lbg_, ubg_, lbx_, ubx_;

  std::vector<Vec14<T>> joint_traj_, sliced_joint_traj_;  // joint reference
};

}  // namespace nlpSolver

#endif  // DYN_MPC_H
