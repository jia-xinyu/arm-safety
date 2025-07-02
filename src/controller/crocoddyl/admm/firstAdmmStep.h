/*! 
 * @file firstAdmmStep.h
 * @brief First step of ADMM-based MPC (dynamics)
 */

#ifndef ADMM_FIRST_H
#define ADMM_FIRST_H

#include <crocoddyl/core/solvers/fddp.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>

#include "solverFunc.h"

template <typename T>
class firstAdmmStep {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  firstAdmmStep(robotModel& robot, T dt, int horizon, const Vec7<T>& q0);
  ~firstAdmmStep() {}

  bool initFirstStep( const Vec6<T>& Qe, T Qs, T R, 
                      const Vec6<T>& Qef, T Qsf, T sigma);
  void updateParam(const Vec7<T>& q, const Vec7<T>& v, const std::vector<SE3>& slice_traj);
  void runFirstStep(size_t iter, const DMat<T>& zMat, const DMat<T>& lamMat);

  const std::shared_ptr<crocoddyl::SolverFDDP>& get_solver() const { return solver_; }
  const std::vector<DVec<T>>& get_result_x() const { return result_x_; }
  const std::vector<DVec<T>>& get_result_u() const { return result_u_; }

 private:
  robotModel robot_;

  // Constants
  T dtMPC;  int N, dim_x, dim_u;

  /* ------------------------ Crocoddyl ------------------------ */
  std::shared_ptr<crocoddyl::SolverFDDP> solver_;
  std::vector<std::shared_ptr<crocoddyl::DifferentialActionModelFreeFwdDynamics>> rtdm_;
  T sigma_;

  /* ----------------------- Optimization ----------------------- */
  Vec14<T> x0_; Vec7<T> q0_;

  std::vector<DVec<T>> x_inits_, u_inits_;
  std::vector<DVec<T>> result_x_, result_u_;
};

#endif  // ADMM_FIRST_H
