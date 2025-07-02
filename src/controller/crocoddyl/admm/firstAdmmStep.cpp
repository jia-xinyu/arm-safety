/*! 
 * @file firstAdmmStep.cpp
 * @brief First step of ADMM-based MPC (dynamics)
 * 
 * The 1st ADMM step focuses on the execution of manipulation tasks,
 * which is formulated as
 *    min ||T ㊀ T_ref||^2_Qef + ||v||^2_Qsf + sum^{N-1}_{i=0} 
 *        ||T ㊀ T_ref||^2_Qe + ||v||^2_Qs + ||u||^2_R +
 *        0.5σ||My - z_{k} + λ_{k}/σ||^2
 *    s.t.
 *        dx = f(x, u)
 * where x = (q, v) is a 14x1 vector; u = tau is a 7x1 vector;
 *       T ㊀ T_ref = log(T^-1 * T_ref); λ = Lagrangian multiplier.
 * 
 * Cost function: task space
 * System model: 2nd-order dynamics (nonlinear)
 * Solver: Crocoddyl
 */

#include "firstAdmmStep.h"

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

/*!
 * Constructor
 */
template <typename T>
firstAdmmStep<T>::firstAdmmStep(robotModel& robot, T dt, int horizon, const Vec7<T>& q0)
    : robot_(robot), dtMPC(dt), N(horizon), q0_(q0) {
  // Dimension of state and control
  dim_x = robot_.dof * 2;
  dim_u = robot_.dof;
}


/*!
 * Initialize MPC (once)
 * @param Qe  : weight of EE pose
 * @param Qs  : weight of smoothness
 * @param R   : weight of control input
 * @param Qef : terminal weight of EE pose
 * @param Qsf : terminal weight of smoothness
 * @param sigma : penalty weight of consistency
 */
template <typename T>
bool firstAdmmStep<T>::initFirstStep( const Vec6<T>& Qe, T Qs, T R, 
                                      const Vec6<T>& Qef, T Qsf, T sigma) {
  // Initial state
  x0_ << q0_, Vec7<T>::Zero();
  SE3 pose_ref = robot_.forwardKinematics(q0_);
  Vec7<T> u0 = robot_.gravityVector(q0_);   // quasi-static, for ADMM init

  // Consistency
  sigma_ = sigma;   // scalar penalty for consistency constraints

  // [1] Initialize state and actuation models
  auto state = std::make_shared<crocoddyl::StateMultibody>(std::make_shared<Model>(robot_.model));
  auto actuation = std::make_shared<crocoddyl::ActuationModelFull>(state);

  // [2] Initialize the objective function
  std::vector<std::shared_ptr<crocoddyl::ActionModelAbstract>> runningModels(N+1);
  for (int i = 0; i < N+1; ++i) {
    auto costModel = std::make_shared<crocoddyl::CostModelSum>(state);

    // [3] Main tasks
    auto goalResidual = std::make_shared<crocoddyl::ResidualModelFramePlacement>(
                            state, robot_.tipFrameId, pose_ref);                    // ||T㊀T*||, T ∈ SE(3)
    auto xResidual = std::make_shared<crocoddyl::ResidualModelState>(state);        // ||x||, x = (q, v), only v
    auto uResidual = std::make_shared<crocoddyl::ResidualModelControlGrav>(state);  // ||u - g_(q)||

    // Different weights
    Vec6<T> goalW = (i < N) ? Qe : Qef;
    auto goalActivation = std::make_shared<crocoddyl::ActivationModelWeightedQuad>(goalW);    // 0.5||r||^2_w
    Vec14<T> vSelection = Vec14<T>::Zero();  vSelection.tail(7) = Vec7<T>::Ones();
    auto vActivation = std::make_shared<crocoddyl::ActivationModelWeightedQuad>(vSelection);  // (0, 1) selects v

    // Costs = goalTracking + vReg + uReg
    auto goalTrackingCost = std::make_shared<crocoddyl::CostModelResidual>(state, goalActivation, goalResidual);
    auto vRegCost = std::make_shared<crocoddyl::CostModelResidual>(state, vActivation, xResidual);
    auto uRegCost = std::make_shared<crocoddyl::CostModelResidual>(state, uResidual);

    // [4] Consistency constraint (ADMM)
    // M*[x; u] = M*y = z_{k} - λ_{k}/σ
    auto xConsistResidual = std::make_shared<crocoddyl::ResidualModelState>(state, x0_);      // ||x - x*||
    auto uConsistResidual = std::make_shared<crocoddyl::ResidualModelControl>(state, u0);     // ||u - u*||

    // Different weights
    Vec14<T> qSelection = Vec14<T>::Zero();  qSelection.head(7) = Vec7<T>::Ones();
    auto qActivation = std::make_shared<crocoddyl::ActivationModelWeightedQuad>(qSelection);  // (1, 0) selects q

    // Costs = xConsist + uConsist ( i.e., σ/2 * ||M*y - (z_{k} - λ_{k}/σ)||^2 )
    auto xConsistCost = std::make_shared<crocoddyl::CostModelResidual>(state, qActivation, xConsistResidual);
    auto uConsistCost = std::make_shared<crocoddyl::CostModelResidual>(state, uConsistResidual);

    // [5] Add running and terminal costs
    if (i < N) {
      costModel->addCost("tipPose", goalTrackingCost, 1);
      costModel->addCost("xReg", vRegCost, Qs);
      costModel->addCost("uReg", uRegCost, R);
      costModel->addCost("xConsist", xConsistCost, sigma);
      costModel->addCost("uConsist", uConsistCost, R*sigma);
    } else {
      costModel->addCost("tipPose", goalTrackingCost, 1);
      costModel->addCost("xReg", vRegCost, Qsf);
      costModel->addCost("xConsist", xConsistCost, sigma);
    }

    // [6] Create action models
    if (i < N) {
      runningModels[i] = std::make_shared<crocoddyl::IntegratedActionModelEuler>(
          std::make_shared<crocoddyl::DifferentialActionModelFreeFwdDynamics>(state, actuation, costModel), dtMPC);
    } else {
      runningModels[i] = std::make_shared<crocoddyl::IntegratedActionModelEuler>(
          std::make_shared<crocoddyl::DifferentialActionModelFreeFwdDynamics>(state, actuation, costModel), 0.);
    }
  }
  // [7] Create an OC problem with N running knots plus a terminal knot
  auto termianlModel = runningModels.back();  runningModels.pop_back();
  auto problem = std::make_shared<crocoddyl::ShootingProblem>(x0_, runningModels, termianlModel);

  // [8] Create a DDP solver for this OC problem
  auto ddp = std::make_shared<crocoddyl::SolverFDDP>(problem);
  ddp->get_problem()->set_nthreads(NUS_THREADS);
  std::cout << "[ADMM_1_Dyn] Num of threads = " << ddp->get_problem()->get_nthreads() << std::endl;  // default number of cores (cpus/2), see "shooting.cpp, line 143"
  ddp->set_th_stop(1e-6);
  std::cout << "[ADMM_1_Dyn] Threshold for stopping = " << ddp->get_th_stop() << std::endl;          // default 1e-9, see "solver-base.cpp, line 245"

  // [9] Warm start
  x_inits_.assign(N, x0_);        // N, should be N+1
  u_inits_ = ddp->get_problem()->quasiStatic_xs(x_inits_);
  x_inits_.push_back(x0_);        // N+1

  ddp->setCallbacks({std::make_shared<crocoddyl::CallbackVerbose>()});  // default level 4
  ddp->solve(x_inits_, u_inits_); // default maxiter = 100, see "kkt.hpp, line 31"
  ddp->setCallbacks({});          // turn off callbacks

  // [10] Get the pointer of action models
  rtdm_.resize(N+1);
  for (int i = 0; i < N; ++i) {
    auto rm = std::static_pointer_cast<crocoddyl::IntegratedActionModelEuler>( ddp->get_problem()->get_runningModels()[i] );
    rtdm_[i] = std::static_pointer_cast<crocoddyl::DifferentialActionModelFreeFwdDynamics>( rm->get_differential() );
  }
  auto tm = std::static_pointer_cast<crocoddyl::IntegratedActionModelEuler>( ddp->get_problem()->get_terminalModel() );
  rtdm_[N] = std::static_pointer_cast<crocoddyl::DifferentialActionModelFreeFwdDynamics>( tm->get_differential() );

  solver_ = ddp;
  std::cout << "[ADMM_1_Dyn] Formulate the 1st step. Solver = [Crocoddyl]." << std::endl;
  return true;
}


/*!
 * Update trajectories over the horizon (outer loop)
 * @param q, v : joint measurement
 * @param slice_traj : reference trajectory
 */
template <typename T>
void firstAdmmStep<T>::updateParam(const Vec7<T>& q, const Vec7<T>& v, const std::vector<SE3>& slice_traj) {
  // Initial state 
  x0_ << q, v;

  // Reference trajectory (Sliced)
  for (int i = 0; i < N+1; ++i) {
    auto res = std::static_pointer_cast<crocoddyl::ResidualModelFramePlacement>( 
                rtdm_[i]->get_costs()->get_costs().find("tipPose")->second->cost->get_residual() );
    res->set_reference(slice_traj[i]);
  }
}


/*!
 * Run the 1st step of ADMM (inner loop) => y_{k+1}
 * @return : joint torque (7x1)
 */
template <typename T>
void firstAdmmStep<T>::runFirstStep(size_t iter, const DMat<T>& zMat, const DMat<T>& lamMat) {
  // Update the consistency
  DMat<T> yMat = zMat - lamMat/sigma_;  // M*[x; u] = M*y = z_{k} - λ_{k}/σ

  static bool firstRun = true;
  if (iter == 0) {
    DMat<T> yMat_tmp(yMat);   // similar to shiftHorizon()
    yMat.leftCols(N) = yMat_tmp.rightCols(N);  yMat.col(N) = yMat.col(N-1);
  }

  // Running models
  for (int i = 0; i < N; ++i) {
    if (firstRun) {
      rtdm_[i]->get_costs()->changeCostStatus("xConsist", 0); // no consistency at the beginning
      rtdm_[i]->get_costs()->changeCostStatus("uConsist", 0);
    } else {
      rtdm_[i]->get_costs()->changeCostStatus("xConsist", 1);
      rtdm_[i]->get_costs()->changeCostStatus("uConsist", 1);
      auto xres = std::static_pointer_cast<crocoddyl::ResidualModelState>( 
                    rtdm_[i]->get_costs()->get_costs().find("xConsist")->second->cost->get_residual() );
      auto ures = std::static_pointer_cast<crocoddyl::ResidualModelControl>( 
                    rtdm_[i]->get_costs()->get_costs().find("uConsist")->second->cost->get_residual() );
      xres->set_reference( yMat.block(0, i, dim_x, 1) );      // (0:nx, i)
      ures->set_reference( yMat.block(dim_x, i, dim_u, 1) );  // (nx:(nx+nu), i)
    }
  }
  // Terminal model
  if (firstRun) {
    rtdm_[N]->get_costs()->changeCostStatus("xConsist", 0);  firstRun = false;
  } else {
    rtdm_[N]->get_costs()->changeCostStatus("xConsist", 1);
    auto tres = std::static_pointer_cast<crocoddyl::ResidualModelState>( 
                  rtdm_[N]->get_costs()->get_costs().find("xConsist")->second->cost->get_residual() );
    tres->set_reference( yMat.block(0, N, dim_x, 1) );        // (0:nx, N)
  }

  
  // Update x0
  solver_->get_problem()->set_x0(x0_);

  // Initial guess using previous solution (similar to shiftHorizon())
  x_inits_ = solver_->get_xs();  u_inits_ = solver_->get_us();
  if (iter == 0) {
    x_inits_.erase(x_inits_.begin(), x_inits_.begin() + 1);
    x_inits_.push_back(x_inits_.back());

    u_inits_.erase(u_inits_.begin(), u_inits_.begin() + 1);
    u_inits_.push_back(u_inits_.back());
  }
  x_inits_[0] = x0_;

  // Solve the DDP
  // Timer t1;
  solver_->solve(x_inits_, u_inits_);  // default maxiter = 100
  // std::cout << "[firstAdmmStep] every step (sec): " << t1.getSeconds() << std::endl;

  // Obtain decision variables: states & controls
  result_x_ = solver_->get_xs();
  result_u_ = solver_->get_us();
}


template class firstAdmmStep<double>;
