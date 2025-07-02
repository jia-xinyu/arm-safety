/*! 
 * @file fddpMPC.cpp
 * @brief FDDP-based Model Predictive Control (MPC) - [Planning]
 *
 * Compared to "safeTaskMPC", this file introduces:
 * 1) Differential Dynamic Programming (DDP) instead of NLP
 * 2) Fast computation of full robot dynamics
 * 3) Quadratic barrier penalties for inequality constraints
 * 
 * The optimization problem is formulated as a DDP problem:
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
 * Solver: Crocoddyl
 */

#include "fddpMPC.h"

// states & actuations
#include <crocoddyl/multibody/states/multibody.hpp>
#include <crocoddyl/multibody/actuations/full.hpp>
// residuals
#include <crocoddyl/core/residuals/control.hpp>
#include <crocoddyl/multibody/residuals/state.hpp>
#include <crocoddyl/multibody/residuals/control-gravity.hpp>
#include <crocoddyl/multibody/residuals/frame-placement.hpp>
#include <crocoddyl/multibody/residuals/pair-collision.hpp>
// activations
#include <crocoddyl/core/activations/2norm-barrier.hpp>
#include <crocoddyl/core/activations/quadratic-barrier.hpp>
#include <crocoddyl/core/activations/weighted-quadratic.hpp>
// costs
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
// integrator
#include <crocoddyl/core/integrator/euler.hpp>
// optctrl & solvers
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/core/solvers/fddp.hpp>
// callbacks
#include <crocoddyl/core/utils/callbacks.hpp>

namespace ddpSolver {

/*!
 * Constructor
 */
template <typename T>
fddpMPC<T>::fddpMPC(robotModel& robot, const solverConfig<T>& config, 
                    const pinObstacles& obstacles, const Vec7<T>& q0)
    : solverBase<T>(robot, config), obstacles_(obstacles), q0_(q0) {
  N = config.N;
  dtMPC = config.dt;

  // Dimension of state and control
  dim_x = robot.dof * 2;
  dim_u = robot.dof;

  // Limit of state and control
  xMax << robot.max_range, robot.velocity_limit;
  xMin << robot.min_range, (- robot.velocity_limit);
  uMax << robot.torque_limit;
  uMin << (- robot.torque_limit);

  // Min distance (m)
  dMin1 = 0.02;
  dMin2 = 0.1;
}


/*!
 * Initialize MPC (once)
 */
template <typename T>
bool fddpMPC<T>::initSolver() {
  // Initial pose
  x0_ << q0_, Vec7<T>::Zero();
  SE3 pose_ref = this->robot_.forwardKinematics(q0_);

  // Collision model (default is false)
  if (!obstacles_.empty()) {
    isObstacle_ = true;
    
    this->data_->collision = std::make_shared<collisionModel<T>>(this->robot_);
    this->data_->collision->addObstacles(obstacles_, false, false); // no self collisions; no print
    nPair = this->data_->collision->getNumPairs();  // nPair = nLink * obstacles
    nLink = this->data_->collision->getNumLinks();
    distList_.assign(nLink, 0.);
    std::cout << "[fddpMPC] Num of obstalces = [" << nPair/nLink << "]" << std::endl;
  }

  // [1] Initialize state and actuation models
  auto state = std::make_shared<crocoddyl::StateMultibody>(std::make_shared<Model>(this->robot_.model));
  auto actuation = std::make_shared<crocoddyl::ActuationModelFull>(state);

  // [2] Initialize the objective function
  std::vector<std::shared_ptr<crocoddyl::ActionModelAbstract>> runningModels(N+1);
  for (int i = 0; i < N+1; ++i) {
    auto costModel = std::make_shared<crocoddyl::CostModelSum>(state);

    // [3] Main tasks
    auto goalResidual = std::make_shared<crocoddyl::ResidualModelFramePlacement>(
                            state, this->robot_.tipFrameId, pose_ref);              // ||T㊀T*||, T ∈ SE(3)
    auto xResidual = std::make_shared<crocoddyl::ResidualModelState>(state);        // ||x||, x = (q, v), only v
    auto uResidual = std::make_shared<crocoddyl::ResidualModelControlGrav>(state);  // ||u - g_(q)||

    // Different weights
    Vec6<T> goalW = (i < N) ? this->config_.Qe : this->config_.Qef;
    auto goalActivation = std::make_shared<crocoddyl::ActivationModelWeightedQuad>(goalW);    // 0.5||r||^2_w
    Vec14<T> vSelection = Vec14<T>::Zero();  vSelection.tail(7) = Vec7<T>::Ones();
    auto vActivation = std::make_shared<crocoddyl::ActivationModelWeightedQuad>(vSelection);  // (0, 1) selects v

    // Costs = goalTracking + vReg + uReg
    auto goalTrackingCost = std::make_shared<crocoddyl::CostModelResidual>(state, goalActivation, goalResidual);
    auto vRegCost = std::make_shared<crocoddyl::CostModelResidual>(state, vActivation, xResidual);
    auto uRegCost = std::make_shared<crocoddyl::CostModelResidual>(state, uResidual);

    // [4] State and control limits  
    crocoddyl::ActivationBounds xbounds(xMin, xMax);    // lb, ub
    crocoddyl::ActivationBounds ubounds(uMin, uMax);
    auto xLimitResidual = std::make_shared<crocoddyl::ResidualModelState>(state);   // ||lb - x||, ||x - ub|| if ~ < 0
    auto uLimitResidual = std::make_shared<crocoddyl::ResidualModelControl>(state);
    auto xLimitActivation = std::make_shared<crocoddyl::ActivationModelQuadraticBarrier>(xbounds);  // 0.5||r||^2, if lb > r > ub
    auto uLimitActivation = std::make_shared<crocoddyl::ActivationModelQuadraticBarrier>(ubounds);
    
    // Costs = xlimit + ulimit
    auto xlimitCost = std::make_shared<crocoddyl::CostModelResidual>(state, xLimitActivation, xLimitResidual);
    auto ulimitCost = std::make_shared<crocoddyl::CostModelResidual>(state, uLimitActivation, uLimitResidual);

    // [5] Add running and terminal costs
    if (i < N) {
      costModel->addCost("tipPose", goalTrackingCost, 1);
      costModel->addCost("xReg", vRegCost, this->config_.Qs);
      costModel->addCost("uReg", uRegCost, this->config_.R);
      costModel->addCost("xLimit", xlimitCost, this->config_.weight_limit);
      costModel->addCost("uLimit", ulimitCost, this->config_.weight_limit);
    } else {
      costModel->addCost("tipPose", goalTrackingCost, 1);
      costModel->addCost("xReg", vRegCost, this->config_.Qsf);
      costModel->addCost("xLimit", xlimitCost, this->config_.weight_limit);
    }

    // [6] Obstacle avoidance (quadratic penalties)
    if (isObstacle_) {
      auto obstacleActivation = std::make_shared<crocoddyl::ActivationModel2NormBarrier>(3, dMin1); // 0.5(||r|| - a)^2, if ||r|| < a
      for (int i = 0; i < nLink; ++i) {     // moving: seven links (1-7), a hand(8), two fingers (9,10)
        int joint_id = i+1 < 7 ? i+1 : 7;   // pair_id, joint_id (link 1-7, joint 1-7; link 8-10, joint 7)
        auto obstacleResidual = std::make_shared<crocoddyl::ResidualModelPairCollision>(state, this->robot_.dof,
            std::make_shared<pinocchio::GeometryModel>(this->data_->collision->geom_model), i, joint_id);

        // Costs = 10 moving links
        auto obstacleCost = std::make_shared<crocoddyl::CostModelResidual>(state, obstacleActivation, obstacleResidual);
        costModel->addCost("link"+std::to_string(i+1)+"_obs", obstacleCost, this->config_.weight_obstacle);
    }}

    // [7] Create action models
    if (i < N) {
      runningModels[i] = std::make_shared<crocoddyl::IntegratedActionModelEuler>(
          std::make_shared<crocoddyl::DifferentialActionModelFreeFwdDynamics>(state, actuation, costModel), dtMPC);
    } else {
      runningModels[i] = std::make_shared<crocoddyl::IntegratedActionModelEuler>(
          std::make_shared<crocoddyl::DifferentialActionModelFreeFwdDynamics>(state, actuation, costModel), 0.);
    }
  }
  // [8] Create an OC problem with N running knots plus a terminal knot
  auto termianlModel = runningModels.back();  runningModels.pop_back();
  auto problem = std::make_shared<crocoddyl::ShootingProblem>(x0_, runningModels, termianlModel);

  // [9] Create a DDP solver for this OC problem
  auto ddp = std::make_shared<crocoddyl::SolverFDDP>(problem);
  ddp->get_problem()->set_nthreads(NUS_THREADS);
  std::cout << "[fddpMPC] Num of threads = " << ddp->get_problem()->get_nthreads() << std::endl;  // default number of cores (cpus/2), see "shooting.cpp, line 143"
  ddp->set_th_stop(1e-6);
  std::cout << "[fddpMPC] Threshold for stopping = " << ddp->get_th_stop() << std::endl;          // default 1e-9, see "solver-base.cpp, line 245"

  // [10] Warm start
  x_inits_.assign(N, x0_);  // N, should be N+1
  u_inits_ = ddp->get_problem()->quasiStatic_xs(x_inits_);
  x_inits_.push_back(x0_);        // N+1

  ddp->setCallbacks({std::make_shared<crocoddyl::CallbackVerbose>()});  // default level 4
  ddp->solve(x_inits_, u_inits_); // default maxiter = 100, see "kkt.hpp, line 31"
  ddp->setCallbacks({});          // turn off callbacks

  // [11] Get the pointer of action models
  rtdm_.resize(N+1);
  for (int i = 0; i < N; ++i) {
    auto rm = std::static_pointer_cast<crocoddyl::IntegratedActionModelEuler>( ddp->get_problem()->get_runningModels()[i] );
    rtdm_[i] = std::static_pointer_cast<crocoddyl::DifferentialActionModelFreeFwdDynamics>( rm->get_differential() );
  }
  auto tm = std::static_pointer_cast<crocoddyl::IntegratedActionModelEuler>( ddp->get_problem()->get_terminalModel() );
  rtdm_[N] = std::static_pointer_cast<crocoddyl::DifferentialActionModelFreeFwdDynamics>( tm->get_differential() );
  // Data for log
  auto r0 = std::static_pointer_cast<crocoddyl::IntegratedActionDataEuler>( ddp->get_problem()->get_runningDatas()[0] );
  rd0_ = std::static_pointer_cast<crocoddyl::DifferentialActionDataFreeFwdDynamics>( r0->differential );

  solver_ = ddp;
  std::cout << "[fddpMPC] Formulate MPC. Horizon = [" << N << "], dt = [" << dtMPC << "]" << std::endl;
  return true;
}


/*!
 * Update parameters before solving MPC (loop)
 * @param iter : mpc iteration
 * @param q, v : joint measurement
 */
template <typename T>
void fddpMPC<T>::updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) {
  // Initial state 
  x0_ << q, v;

  // Slice reference trajectory
  sliceTrajectory<SE3>(iter, N, this->task_traj_, this->sliced_traj_);

  for (int i = 0; i < N+1; ++i) {
    auto res = std::static_pointer_cast<crocoddyl::ResidualModelFramePlacement>( 
                rtdm_[i]->get_costs()->get_costs().find("tipPose")->second->cost->get_residual() );
    res->set_reference(this->sliced_traj_[i]);
  }

  // Obstacle distances (for log)
  if (isObstacle_) {
    distList_.clear();
    for (int i = 0; i < nLink; ++i) {
      auto res_obs = std::static_pointer_cast<crocoddyl::ResidualDataPairCollision>( 
                      rd0_->costs->costs.find("link"+std::to_string(i+1)+"_obs")->second->residual );
      distList_.push_back( res_obs->geometry.distanceResults[i].min_distance );
  }}
}


/*!
 * Solve MPC in every step (loop, call updateParam() first)
 * @return : joint torque (7x1)
 */
template <typename T>
Vec7<T> fddpMPC<T>::runSolver() {
  // Update x0
  solver_->get_problem()->set_x0(x0_);

  // Initial guess using previous solution (similar to shiftHorizon())
  x_inits_ = solver_->get_xs();
  x_inits_.erase(x_inits_.begin(), x_inits_.begin() + 1);
  x_inits_.push_back(x_inits_.back());

  u_inits_ = solver_->get_us();
  u_inits_.erase(u_inits_.begin(), u_inits_.begin() + 1);
  u_inits_.push_back(u_inits_.back());

  x_inits_[0] = x0_;

  // Solve the DDP
  Timer t1;
  solver_->solve(x_inits_, u_inits_);  // default maxiter = 100
  this->data_->log.t_solve = t1.getSeconds();

  // Obtain decision variables: states & controls
  result_x_ = solver_->get_xs();
  result_u_ = solver_->get_us();

  // Extract the first control
  return result_u_[0];
}


/*!
 * Log commands and measurements in the computation
 */
template <typename T>
void fddpMPC<T>::updateResult(bool isLog) {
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
    if (isObstacle_) this->data_->log.distances = distList_;
  }

  // [5] MPC attributes
  if (isObstacle_) this->data_->isObstacle = true;
}


template class fddpMPC<double>;

}  // namespace ddpSolver
