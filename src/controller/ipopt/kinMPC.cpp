/*! 
 * @file kinMPC.cpp
 * @brief Kinematics-based Model Predictive Control (MPC) - [Tracking]
 *
 * [1] Joint-space cost function; 1st-order kinematic model
 *    min ||x_ref - x||^2_Qf + sum^{N-1}_{i=0} 
 *        ||x_ref - x||^2_Q + ||u||^2_R 
 *    s.t.
 *        dx = f(x, u)
 *        x_min <= x <= x_max
 *        u_min <= u <= u_max
 * where x = q is a 7x1 vector; u = v is a 7x1 vector.
 * 
 * [2] Task-space cost function; 1st-order kinematic model
 *    min ||Vb_ref - Jb*(q-q0))||^2_Qef + sum^{N-1}_{i=0} 
 *        ||Vb_ref - Jb*(q-q0))||^2_Qe + ||u||^2_R 
 *    s.t.
 *        dx = f(x, u)
 *        x_min <= x <= x_max
 *        u_min <= u <= u_max
 * where x = q is a 7x1 vector; u = v is a 7x1 vector;
 *       Vb_ref = T0 ㊀ T_ref = log(T0^-1 * T_ref); T0 = FK(q0).
 * 
 * Both are formulated as nonlinear programs (NLP)
 * Solver: IPOPT (CasADi)
 */

#include "kinMPC.h"

namespace nlpSolver {

/*!
 * Constructor
 */
template <typename T>
kinMPC<T>::kinMPC(robotModel& robot, const solverConfig<T>& config, bool isJointSpace)
    : solverBase<T>(robot, config), isJointSpace_(isJointSpace) {
  N = config.N;
  dtMPC = config.dt;

  // Dimension of state and control
  dim_x = robot.dof;
  dim_u = robot.dof;

  // Limit of state and control
  xMax << robot.max_range;
  xMin << robot.min_range;
  uMax << robot.velocity_limit;
  uMin << (- robot.velocity_limit);
}


/*!
 * Initialize MPC (once)
 */
template <typename T>
bool kinMPC<T>::initSolver() {
  // Initialize states & controls over the horizon
  x_inits_.assign((N+1)*dim_x, 0.);
  u_inits_.assign(N*dim_u, 0.);
  result_x_.assign((N+1)*dim_x, 0.);
  result_u_.assign(N*dim_u, 0.);

  /* --------------------------- CasADi --------------------------- */
  // State & control variables
  x_opts_ = casadi::SX::sym("x", dim_x, N+1); // 0, 1, ..., N-1, N
  u_opts_ = casadi::SX::sym("u", dim_u, N);   // 0, 1, ..., N-1
  
  // Parameters (initial state / current state)
  x0_ca_ = casadi::SX::sym("x_0", dim_x);

  // Parameters (joint-space reference)
  x_refs_ = casadi::SX::sym("x_ref", dim_x, N+1);

  // Parameters (EE position & orientation)
  J0_ca_ = casadi::SX::sym("Jb", 6, this->robot_.dof);  // Jacobian matrix (in body frame)
  Vb_refs_ = casadi::SX::sym("Vb", 6, N+1);             // EE target pose (in body frame)

  // Symbolic state space equation
  state_space_func_ = this->robot_.discreteKinematics(dtMPC, 1);  // 1st order

  // Set cost function, constraints, solver settings
  if (isJointSpace_) {
    setCost_(this->config_.Q, this->config_.R, this->config_.Qf);
    std::cout << "[kinMPC] -----> Joint Space <-----" << std::endl;
  } else {
    setCost_(this->config_.Qe, this->config_.R, this->config_.Qef);
    std::cout << "[kinMPC] -----> Task Space <-----" << std::endl;
  }
  setEqualityConstraint_();
  setInEqualityConstraint_();
  setSolver_();

  std::cout << "[kinMPC] Formulate MPC. Horizon = [" << N 
            << "], dt = [" << dtMPC << "]" << std::endl;
  return true;
}


/*!
 * Cost function (joint space)
 * @param Q  : weight of joint state
 * @param R  : weight of control input
 * @param Qf : terminal weight of joint state
 */
template <typename T>
void kinMPC<T>::setCost_(T Q, T R, T Qf) {
  // Weights
  casadi::DM Q_ca = casadi::DM::eye(dim_x);
  casadi::DM Qf_ca = casadi::DM::eye(dim_x);
  casadi::DM R_ca = casadi::DM::eye(dim_u);
  for(int i = 0; i < dim_x; ++i) 
    { Q_ca(i, i) = Q;   Qf_ca(i, i) = Qf; }
  for(int i = 0; i < dim_u; ++i) 
    { R_ca(i, i) = R; }

  // Cost function
  obj_ = 0.;
  casadi::SX x_errs = x_opts_ - x_refs_;
  for (int i = 0; i < N; ++i) {
    obj_ += casadi::SX::mtimes( casadi::SX::mtimes( x_errs(all, i).T(), Q_ca ), x_errs(all, i) ) 
         +  casadi::SX::mtimes( casadi::SX::mtimes( u_opts_(all, i).T(), R_ca ), u_opts_(all, i) );
  }
  obj_ += casadi::SX::mtimes( casadi::SX::mtimes( x_errs(all, N).T(), Qf_ca), x_errs(all, N) );
}


/*!
 * Cost function (EE space)
 * @param Qe  : weight of EE pose
 * @param R   : weight of control input
 * @param Qef : terminal weight of EE pose
 */
template <typename T>
void kinMPC<T>::setCost_(const Vec6<T>& Qe, T R, const Vec6<T>& Qef) {
  // Weights
  casadi::DM Qe_ca = casadi::DM::eye(6);
  casadi::DM Qef_ca = casadi::DM::eye(6);
  casadi::DM R_ca = casadi::DM::eye(dim_u);
  for(int i = 0; i < 6; ++i) 
    { Qe_ca(i, i) = Qe[i];  Qef_ca(i, i) = Qef[i]; }
  for(int i = 0; i < dim_u; ++i) 
    { R_ca(i, i) = R; }

  // Cost function
  obj_ = 0.;
  for (int i = 0; i < N+1; ++i) {
    // EE pose error = Vb_ref - Jb*(x-x0)
    casadi::SX pose_err = Vb_refs_(all, i) - casadi::SX::mtimes(J0_ca_, (x_opts_(all, i) - x0_ca_));

    if (i < N) {
      obj_ += casadi::SX::mtimes( casadi::SX::mtimes( pose_err.T(), Qe_ca ), pose_err )
           +  casadi::SX::mtimes( casadi::SX::mtimes( u_opts_(all, i).T(), R_ca ), u_opts_(all, i) );
    } else {
      obj_ += casadi::SX::mtimes( casadi::SX::mtimes( pose_err.T(), Qef_ca ), pose_err );
    }
  }
}


/*!
 * Equality constraints (initial state, dynamics equation)
 */
template <typename T>
void kinMPC<T>::setEqualityConstraint_() {
  // [1] Initial state
  g_ = x_opts_(all, 0) - x0_ca_;

  // [2] Multiple shooting method
  casadi::SX x_next;
  for (int i = 0; i < N; ++i) {
    x_next = state_space_func_(casadi::SXVector {x_opts_(all, i), u_opts_(all, i)}).at(0);
    g_ = casadi::SX::vertcat( {g_, x_opts_(all, i+1) - x_next} );
  }

  // Upper bound & Lower bound (zero vector)
  ubg_.assign(dim_x*(N+1), 0.);
  lbg_.assign(dim_x*(N+1), 0.);
  
  std::cout << "[kinMPC] Num of lbg <= g(x,p) <= ubg : " << g_.size() << std::endl;
  // 77 = 7*(N+1) (N = 10)
}


/*!
 * Inequality constraints (state limit, control limit)
 */
template <typename T>
void kinMPC<T>::setInEqualityConstraint_() {
  ubx_.clear();
  lbx_.clear();

  // [1] States (x_opts)
  std::vector<T> x_max(dim_x), x_min(dim_x);
  Vec7<T>::Map(x_max.data(), dim_x) = xMax;  // DM (vector) <= Eigen
  Vec7<T>::Map(x_min.data(), dim_x) = xMin;
  for (int i = 0; i < N+1; ++i) {
    ubx_.insert(ubx_.end(), x_max.begin(), x_max.end());
    lbx_.insert(lbx_.end(), x_min.begin(), x_min.end());
  }

  // [2] Controls (u_opts)
  std::vector<T> u_max(dim_u), u_min(dim_u);
  Vec7<T>::Map(u_max.data(), dim_u) = uMax;  // DM (vector) <= Eigen
  Vec7<T>::Map(u_min.data(), dim_u) = uMin;
  for (int i = 0; i < N; ++i) {
    ubx_.insert(ubx_.end(), u_max.begin(), u_max.end());
    lbx_.insert(lbx_.end(), u_min.begin(), u_min.end());
  }
}


/*!
 * Solver settings
 * @note : casadi::SX::reshape is different, 1st column, 2nd column, ...
 */
template <typename T>
void kinMPC<T>::setSolver_() {
  // Make (X, U) one column (vector)
  casadi::SX x_ca = casadi::SX::vertcat({ casadi::SX::reshape(x_opts_, -1, 1),
                                          casadi::SX::reshape(u_opts_, -1, 1) });
  // Make (x0, Xref, ...) one column (vector)
  casadi::SX p_ca;
  if (isJointSpace_) {
    p_ca = casadi::SX::vertcat({casadi::SX::reshape(x0_ca_, -1, 1),
                                casadi::SX::reshape(x_refs_, -1, 1) });
  } else {
    p_ca = casadi::SX::vertcat({casadi::SX::reshape(x0_ca_, -1, 1),
                                casadi::SX::reshape(J0_ca_, -1, 1),
                                casadi::SX::reshape(Vb_refs_, -1, 1) });
  }
  solver_ = setCasADiSolver<casadi::SX>(x_ca, obj_, p_ca, g_, "IPOPT", "kinMPC");
}


/*!
 * Update parameters before solving MPC (loop)
 * @param iter : mpc iteration
 * @param q, v : joint measurement
 */
template <typename T>
void kinMPC<T>::updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) {
  // Initial state
  x0_.resize(dim_x);  Vec7<T>::Map(x0_.data(), dim_x) = q;  (void)v;

  if (isJointSpace_) {
    // Slice reference trajectory
    sliceTrajectory<Vec7<T>>(iter, N, joint_traj_, sliced_joint_traj_);

    // Reference trajectory (std::vector <= Eigen)
    std::vector<T> xi(dim_x);
    xref_trajs_.clear();
    for (int i = 0; i < N+1; ++i) {
      Vec7<T>::Map(xi.data(), dim_x) = sliced_joint_traj_[i];
      xref_trajs_.insert(xref_trajs_.end(), xi.begin(), xi.end());
    }

  } else {
    // EE pose
    SE3 SE3_0 = this->robot_.forwardKinematics(q);

    // Jacobian in body frame
    Mat67<T> Jb = this->robot_.computeJacobianLocal(q);
    std::vector<T> Ji(6);
    J0_.clear();
    for (int k = 0; k < Jb.cols(); ++k) {
      Vec6<T>::Map(Ji.data(), 6) = Jb.col(k);
      J0_.insert(J0_.end(), Ji.begin(), Ji.end());
    }
    
    // Slice reference trajectory
    sliceTrajectory<SE3>(iter, N, this->task_traj_, this->sliced_traj_);

    // Reference trajectory (std::vector <= Eigen)
    Vb_trajs_.clear();
    std::vector<T> pi(6);
    for (int i = 0; i < N+1; ++i) {
      Vec6<T>::Map(pi.data(), 6) = pinocchio::log6(SE3_0.actInv(this->sliced_traj_[i])).toVector();
      Vb_trajs_.insert(Vb_trajs_.end(), pi.begin(), pi.end());
    }
  } // isJointSpace_
}


/*!
 * Solve MPC in every step (loop, call updateParam() first)
 * @return : joint velocity (7x1)
 */
template <typename T>
Vec7<T> kinMPC<T>::runSolver() {
  std::vector<T> param, init;

  // Set parameters for initial state and reference (same order as solver settings)
  param.insert(param.end(), x0_.begin(), x0_.end());
  if (isJointSpace_) {
    param.insert(param.end(), xref_trajs_.begin(), xref_trajs_.end());            
  } else {
    param.insert(param.end(), J0_.begin(), J0_.end());
    param.insert(param.end(), Vb_trajs_.begin(), Vb_trajs_.end());
  }

  // Set decision variables to initial guess (all 0 at intial)
  shiftHorizon<T>(result_x_, result_u_, dim_x, dim_u);
  x_inits_ = result_x_;   u_inits_ = result_u_;

  init.insert(init.end(), x_inits_.begin(), x_inits_.end());
  init.insert(init.end(), u_inits_.begin(), u_inits_.end());            

  // Solve the NLP
  casadi::DMDict arg = {{"p", param},   {"x0", init},
                        {"lbx", lbx_},   {"ubx", ubx_},
                        {"lbg", lbg_},   {"ubg", ubg_}};
  Timer t1;
  std::map<std::string, casadi::DM> result = solver_(arg);
  this->data_->log.t_solve = t1.getSeconds();
  std::vector<T> result_all(result.at("x"));

  // Obtain decision variables: states & controls
  result_x_.assign( result_all.begin(),
                    result_all.begin() + (N+1)*dim_x);
  result_u_.assign( result_all.begin() + (N+1)*dim_x,
                    result_all.end());

  // Extract the first control
  Vec7<T> u0;
  for (int i = 0; i < dim_u; ++i) {
    u0[i] = result_u_[i];
  }
  return u0;
}


/*!
 * Log commands and measurements in the computation
 */
template <typename T>
void kinMPC<T>::updateResult(bool isLog) {
  const int& dof = this->robot_.dof;

  for (int i = 0; i < dof; ++i) {
    // [1] Desired joint command
    this->data_->cmd.q[i] = result_x_[dim_x + i];  // 2nd group
    this->data_->cmd.v[i] = result_u_[i];          // 1st group

    // [2] Current joint measurement
    this->data_->data.q[i] = result_x_[i];         // 1st group
  }
  
  if (isLog) {
    // [3] Predicted states
    this->data_->predict.clear();
    std::vector<T> x(dim_x); Vec7<T> xVec;
    for (int i = 0; i < N+1; ++i) {
      // Slice (Eigen <= std::vector)
      x.assign(result_x_.begin() + dim_x*i, result_x_.begin() + dim_x*(i+1));
      xVec = Vec7<T>::Map(x.data(), dim_x);

      this->data_->predict.push_back( xVec );
    }
  }
}


template class kinMPC<double>;

}  // namespace nlpSolver
