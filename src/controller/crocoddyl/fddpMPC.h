/*! 
 * @file fddpMPC.h
 * @brief FDDP-based Model Predictive Control (MPC) - [Planning]
 */

#ifndef FDDP_TASK_MPC_H
#define FDDP_TASK_MPC_H

#include <crocoddyl/core/solvers/fddp.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>

#include "solverFunc.h"

namespace ddpSolver {

template <typename T>
class fddpMPC : public solverBase<T> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  fddpMPC(robotModel& robot, const solverConfig<T>& config, 
          const pinObstacles& obstacles, const Vec7<T>& q0);
  ~fddpMPC() {}

  bool initSolver() override;
  void updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) override;
  Vec7<T> runSolver() override;
  void updateResult(bool isLog = false) override;

 private:
  // Constants
  T dtMPC;  int N, dim_x, dim_u;
  Vec14<T> xMax, xMin;  Vec7<T> uMax, uMin;
  T dMin1, dMin2;  int nPair, nLink;

  // Obstacle avoidance
  pinObstacles obstacles_;
  bool isObstacle_ = false;  std::vector<T> distList_;   // for log

  // FDDP parameters
  Vec14<T> x0_; Vec7<T> q0_;

  /* ------------------------ Crocoddyl ------------------------ */
  std::shared_ptr<crocoddyl::SolverFDDP> solver_;
  std::vector<std::shared_ptr<crocoddyl::DifferentialActionModelFreeFwdDynamics>> rtdm_;
  std::shared_ptr<crocoddyl::DifferentialActionDataFreeFwdDynamics> rd0_;

  /* --------------------------- MPC --------------------------- */
  std::vector<DVec<T>> x_inits_, u_inits_;
  std::vector<DVec<T>> result_x_, result_u_;
};

}  // namespace ddpSolver

#endif  // FDDP_TASK_MPC_H
