/*! 
 * @file admmMPC.h
 * @brief ADMM-based Model Predictive Control (MPC) - [Planning]
 */

#ifndef ADMM_TASK_MPC_H
#define ADMM_TASK_MPC_H

#include <crocoddyl/core/solvers/fddp.hpp>

#include "solverFunc.h"
#include "firstAdmmStep.h"
#include "secondAdmmStep.h"

namespace ddpSolver {

template <typename T>
class admmMPC : public solverBase<T> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  admmMPC(robotModel& robot, const solverConfig<T>& config, 
          const pinObstacles& obstacles, const Vec7<T>& q0);
  ~admmMPC() {}
  
  bool initSolver() override;
  void updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) override;
  Vec7<T> runSolver() override;
  void updateResult(bool isLog = false) override;

 private:
  std::shared_ptr<firstAdmmStep<T>> admmDyn_;
  std::shared_ptr<secondAdmmStep<T>> admmKin_;

  // Constants
  T dtMPC;  int N, dim_x, dim_u;

  // Obstacle avoidance
  pinObstacles obstacles_;

  // ADMM parameters
  DMat<T> yMat_, zMat_, lamMat_;
  Vec7<T> q0_;

  /* --------------------------- MPC --------------------------- */
  std::vector<Vec14<T>> result_x_;
  std::vector<Vec7<T>> result_u_;
};

}  // namespace ddpSolver

#endif  // ADMM_TASK_MPC_H
