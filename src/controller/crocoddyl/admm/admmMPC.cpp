/*! 
 * @file admmMPC.cpp
 * @brief ADMM-based Model Predictive Control (MPC) - [Planning]
 *
 * Compared to "fddpMPC", this file introduces:
 * 1) Alternating Direction Method of Multipliers (ADMM)
 * 2) Efficient computation of full robot dynamics
 * 3) Strict enforcement of inequality constraints
 * 
 * The optimization problem is formulated as
 *    min ||T ㊀ T_ref||^2_Qef + ||v||^2_Qsf + sum^{N-1}_{i=0} 
 *        ||T ㊀ T_ref||^2_Qe + ||v||^2_Qs + ||u||^2_R 
 *    s.t.
 *        dx = f(x, u)
 *        x_min <= x <= x_max
 *        u_min <= u <= u_max
 *        d_min <= d = d0 + nT*J*(q-q0)
 * where x = (q, v) is a 14x1 vector; u = tau is a 7x1 vector;
 *       T ㊀ T_ref = log(T^-1 * T_ref).
 * 
 * Cost function: task space
 * System model: 2nd-order dynamics (nonlinear)
 * Solver: Crocoddyl + qpOASES
 */

#include "admmMPC.h"

namespace ddpSolver {

/*!
 * Constructor
 */
template <typename T>
admmMPC<T>::admmMPC(robotModel& robot, const solverConfig<T>& config, 
                    const pinObstacles& obstacles, const Vec7<T>& q0)
    : solverBase<T>(robot, config), obstacles_(obstacles), q0_(q0) {
  N = config.N;
  dtMPC = config.dt;

  // Dimension of state and control
  dim_x = robot.dof * 2;
  dim_u = robot.dof;
}


/*!
 * Initialize MPC (once)
 */
template <typename T>
bool admmMPC<T>::initSolver() {
  // ADMM 1st step - dynamics
  admmDyn_ = std::make_shared<firstAdmmStep<T>>(this->robot_, dtMPC, N, q0_);
  admmDyn_->initFirstStep(this->config_.Qe, this->config_.Qs, this->config_.R, 
                          this->config_.Qef, this->config_.Qsf, this->config_.sigma);

  // ADMM 2nd step - kinematics
  admmKin_ = std::make_shared<secondAdmmStep<T>>(this->robot_, dtMPC, N);
  admmKin_->initSecondStep(this->config_.sigma, obstacles_);
  this->data_->collision = admmKin_->getCollisionModel();

  // Clear yMat_, zMat_, lamMat_
  const int rows = dim_x + dim_u;
  yMat_ = DMat<T>::Zero(rows, N+1);
  zMat_ = DMat<T>::Zero(rows, N+1);
  lamMat_ = DMat<T>::Zero(rows, N+1);
  
  std::cout << "[admmMPC] Formulate MPC. Horizon = [" << N 
            << "], dt = [" << dtMPC << "]" << std::endl;
  return true;
}


/*!
 * Update parameters before solving MPC (loop)
 * @param iter : mpc iteration
 * @param q, v : joint measurement
 */
template <typename T>
void admmMPC<T>::updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) {
  // Slice reference trajectory
  sliceTrajectory<SE3>(iter, N, this->task_traj_, this->sliced_traj_);

  admmDyn_->updateParam(q, v, this->sliced_traj_);
  admmKin_->updateParam(q, v);
}


/*!
 * Solve MPC in every step (loop, call updateParam() first)
 * @return : joint torque (7x1)
 */
template <typename T>
Vec7<T> admmMPC<T>::runSolver() {
  std::vector<DVec<T>> x_dyns, u_dyns;
  std::vector<Vec14<T>> x_kins;   std::vector<Vec7<T>> u_kins;

  // Solve the DDP
  Timer t1;
  int iter(0);  bool flag_solved(false);  T t_solve(0.), res_primal(0.), res_dual(0.);

  while (iter < this->config_.max_iter) {
    // [1] Primal variable - dynamics
    admmDyn_->runFirstStep(iter, zMat_, lamMat_);
    x_dyns = admmDyn_->get_result_x();
    u_dyns = admmDyn_->get_result_u();

    // DMat<T> <= std::vector<DVec<T>>
    for (int i = 0; i < N; ++i) {
      yMat_.block(0, i, dim_x, 1) = x_dyns[i];
      yMat_.block(dim_x, i, dim_u, 1) = u_dyns[i];
    }
    yMat_.block(0, N, dim_x, 1) = x_dyns.back();

    // [2] Primal variable - kinematics
    admmKin_->runSecondStep(iter, yMat_, lamMat_);
    x_kins = admmKin_->get_result_x();
    u_kins = admmKin_->get_result_u();

    // DMat<T> <= std::vector<DVec<T>>
    for (int i = 0; i < N; ++i) {
      zMat_.block(0, i, dim_x, 1) = x_kins[i];
      zMat_.block(dim_x, i, dim_u, 1) = u_kins[i];
    }
    zMat_.block(0, N, dim_x, 1) = x_kins.back();

    // [3] Dual variable
    DMat<T> lamMat_pre(lamMat_);  // for dual residual
    lamMat_ += this->config_.sigma * (yMat_ - zMat_);
    iter++;

    // Termination - primal & dual residuals
    res_primal = (yMat_.topRows(7) - zMat_.topRows(7)).cwiseAbs().maxCoeff();       // M*y_{k+1} - z_{k+1}
    res_dual = (lamMat_.topRows(7) - lamMat_pre.topRows(7)).cwiseAbs().maxCoeff();  // λ_{k+1} - λ_{k}

    // Thresholds, default = 1e-5
    // if (res_primal < this->config_.th_primal && res_dual < this->config_.th_dual) {
    if (res_primal < this->config_.th_primal) {
      flag_solved = true;
      break;
    }
    std::cout << "[admmMPC] iter = [" << iter << "]" << std::endl;
  }
  // Log
  t_solve = t1.getSeconds();
  this->data_->log.t_solve = t_solve;
  this->data_->log.admm_iter = iter;
  this->data_->log.admm_res_primal = res_primal;
  this->data_->log.admm_res_dual = res_dual;

  if (this->config_.ifPrint) {
    std::cout << "[admmMPC] Num of iterations = [" << iter << "], "
              << "if solved = [" << flag_solved << "], "
              << "time = [" << t_solve << "], "
              << "primal residual = [" << res_primal << "], "
              << "dual residual = [" << res_dual << "]" << std::endl;
  }

  // Obtain decision variables: states & controls
  result_x_ = x_kins;  result_u_ = u_kins;

  // Extract the first control
  return result_u_[0];
}


/*!
 * Log commands and measurements in the computation
 */
template <typename T>
void admmMPC<T>::updateResult(bool isLog) {
  const int& dof = this->robot_.dof;

  // [1] Desired joint command
  this->data_->cmd.q = result_x_[1].head(dof);   // 2nd group
  this->data_->cmd.v = result_x_[1].tail(dof);   // 2nd group
  this->data_->cmd.tau = result_u_[0];           // 1st group

  // [2] Current joint measurement
  this->data_->data.q = result_x_[0].head(dof);  // 1st group
  this->data_->data.v = result_x_[0].tail(dof);  // 1st group
  
  if (isLog) {
    // [3] Predicted states
    this->data_->predict.clear();
    for (int i = 0; i < N+1; ++i) {
      this->data_->predict.push_back( result_x_[i].head(dof) );
    }

    // [4] Others
    if (admmKin_->getIsObstacle()) 
      this->data_->log.distances = admmKin_->getDistance();
  }

  // [5] MPC attributes
  if (admmKin_->getIsObstacle()) this->data_->isObstacle = true;
}


template class admmMPC<double>;

}  // namespace ddpSolver
