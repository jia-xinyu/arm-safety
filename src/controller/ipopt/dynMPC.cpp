/*! 
 * @file dynMPC.cpp
 * @brief Dynamics-based Model Predictive Control (MPC) - [Tracking]
 *
 * [1] Joint-space cost function; 2nd-order dynamic model
 *    min ||q_ref - q||^2_Qf + ||v||^2_Qsf + sum^{N-1}_{i=0} 
 *        ||q_ref - q||^2_Q + ||v||^2_Qs + ||u||^2_R 
 *    s.t.
 *        dx = f(x, u)
 *        x_min <= x <= x_maxs
 *        u_min <= u <= u_max
 * where x = (q, v) is a 14x1 vector; u = tau is a 7x1 vector.
 * 
 * [2] Task-space cost function; 2nd-order dynamic model
 *    min ||Vb_ref - Jb*(q-q0))||^2_Qef + ||v||^2_Qsf + sum^{N-1}_{i=0} 
 *        ||Vb_ref - Jb*(q-q0))||^2_Qe + ||v||^2_Qs + ||u||^2_R 
 *    s.t.
 *        dx = f(x, u)
 *        x_min <= x <= x_max
 *        u_min <= u <= u_max
 * where x = (q, v) is a 14x1 vector; u = tau is a 7x1 vector;
 *       Vb_ref = T0 ㊀ T_ref = log(T0^-1 * T_ref); T0 = FK(q0).
 * 
 * Both are formulated as nonlinear programs (NLP)
 * Solver: IPOPT (CasADi)
 */

#include "dynMPC.h"

namespace nlpSolver {

/*!
 * Constructor
 */
template <typename T>
dynMPC<T>::dynMPC(robotModel& robot, const solverConfig<T>& config, bool isJointSpace)
    : solverBase<T>(robot, config), isJointSpace_(isJointSpace) {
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

  // Default using linearized dynamics
  isLinearized_ = true;
}


/*!
 * Initialize MPC (once)
 */
template <typename T>
bool dynMPC<T>::initSolver() {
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
  if (isLinearized_) {
    state_space_func_ = this->robot_.discreteDynamics(dtMPC, true); // linearization
    x_eqs_ = casadi::SX::sym("x_eq_", dim_x, N+1);
    u_eqs_ = casadi::SX::sym("u_eq_", dim_u, N);
    std::cout << "[dynMPC] -----> Linearized Model <-----" << std::endl;
  } else {
    state_space_func_ = this->robot_.discreteDynamics(dtMPC, false);
    std::cout << "[dynMPC] -----> Nonlinear Model <-----" << std::endl;
  }

  // Set cost function, constraints, solver settings
  if (isJointSpace_) {
    setCost_( this->config_.Q, this->config_.Qs, this->config_.R, 
              this->config_.Qf, this->config_.Qsf);
    std::cout << "[dynMPC] -----> Joint Space <-----" << std::endl;
  } else {
    setCost_( this->config_.Qe, this->config_.Qs, this->config_.R, 
              this->config_.Qef, this->config_.Qsf);
    std::cout << "[dynMPC] -----> Task Space <-----" << std::endl;
  }
  setEqualityConstraint_();
  setInEqualityConstraint_();
  setSolver_();

  std::cout << "[dynMPC] Formulate MPC. Horizon = [" << N 
            << "], dt = [" << dtMPC << "]" << std::endl;
  
  return true;
}


/*!
 * Cost function (joint space)
 * @param Q   : weight of joint state
 * @param Qs  : weight of smoothness
 * @param R   : weight of control input
 * @param Qf  : terminal weight of joint state
 * @param Qsf : terminal weight of smoothness
 */
template <typename T>
void dynMPC<T>::setCost_(T Q, T Qs, T R, T Qf, T Qsf) {
  // Weights
  casadi::DM Q_ca = casadi::DM::eye(dim_x);
  casadi::DM Qf_ca = casadi::DM::eye(dim_x);
  casadi::DM R_ca = casadi::DM::eye(dim_u);
  for(int i = 0; i < dim_x/2; ++i)
    { Q_ca(i, i) = Q;   Qf_ca(i, i) = Qf; }
  for(int i = dim_x/2; i < dim_x; ++i)
    { Q_ca(i, i) = Qs;  Qf_ca(i, i) = Qsf; }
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
 * @param Qs  : weight of smoothness
 * @param R   : weight of control input
 * @param Qef : terminal weight of EE pose
 * @param Qsf : terminal weight of smoothness
 */
template <typename T>
void dynMPC<T>::setCost_(const Vec6<T>& Qe, T Qs, T R, const Vec6<T>& Qef, T Qsf) {
  // Weights
  casadi::SX Qe_ca = casadi::SX::eye(6);        // SX <= DM
  casadi::SX Qef_ca = casadi::SX::eye(6);
  casadi::DM Qs_ca = casadi::DM::eye(dim_x/2);  // smoothness or damping
  casadi::DM Qsf_ca = casadi::DM::eye(dim_x/2);
  casadi::DM R_ca = casadi::DM::eye(dim_u);
  for(int i = 0; i < 6; ++i) 
    { Qe_ca(i, i) = Qe[i];  Qef_ca(i, i) = Qef[i]; }
  for(int i = 0; i < dim_x/2; ++i) 
    { Qs_ca(i, i) = Qs;  Qsf_ca(i, i) = Qsf; }
  for(int i = 0; i < dim_u; ++i) 
    { R_ca(i, i) = R; }

  // Cost function
  obj_ = 0.;
  for (int i = 0; i < N+1; ++i) {
    casadi::SX q_opt = x_opts_(casadi::Slice(0, 7), i);
    casadi::SX v_opt = x_opts_(casadi::Slice(7, 14), i);

    // EE pose error = Vb_ref - Jb*(x-x0)
    casadi::SX pose_err = Vb_refs_(all, i) - casadi::SX::mtimes(J0_ca_, (q_opt - x0_ca_(casadi::Slice(0, 7))));

    if (i < N) {
      obj_ += casadi::SX::mtimes( casadi::SX::mtimes( pose_err.T(), Qe_ca ), pose_err )
           +  casadi::SX::mtimes( casadi::SX::mtimes( v_opt.T(), Qs_ca ), v_opt )
           +  casadi::SX::mtimes( casadi::SX::mtimes( u_opts_(all, i).T(), R_ca ), u_opts_(all, i) );
    } else {
      obj_ += casadi::SX::mtimes( casadi::SX::mtimes( pose_err.T(), Qef_ca ), pose_err )
           +  casadi::SX::mtimes( casadi::SX::mtimes( v_opt.T(), Qsf_ca ), v_opt );
    }
  }
}


/*!
 * Equality constraints (initial state, dynamics equation)
 */
template <typename T>
void dynMPC<T>::setEqualityConstraint_() {
  // [1] Initial state
  g_ = x_opts_(all, 0) - x0_ca_;

  // [2] Multiple shooting method
  casadi::SX x_next;
  for (int i = 0; i < N; ++i) {
    if (isLinearized_) {
      x_next = state_space_func_(casadi::SXVector {x_opts_(all, i), u_opts_(all, i), x_eqs_(all, i), u_eqs_(all, i)}).at(0);
    } else {
      x_next = state_space_func_(casadi::SXVector {x_opts_(all, i), u_opts_(all, i)}).at(0);
    }
    g_ = casadi::SX::vertcat( {g_, x_opts_(all, i+1) - x_next} );
  }

  // Upper bound & Lower bound (zero vector)
  ubg_.assign(dim_x*(N+1), 0.);
  lbg_.assign(dim_x*(N+1), 0.);
  
  std::cout << "[dynMPC] Num of lbg <= g(x,p) <= ubg : " << g_.size() << std::endl;
  // 154 = 14*(N+1) (N = 10)
}


/*!
 * Inequality constraints (state limit, control limit)
 */
template <typename T>
void dynMPC<T>::setInEqualityConstraint_() {
  ubx_.clear();
  lbx_.clear();
  
  // [1] States (x_opts)
  std::vector<T> x_max(dim_x), x_min(dim_x);
  Vec14<T>::Map(x_max.data(), dim_x) = xMax;  // DM (vector) <= Eigen
  Vec14<T>::Map(x_min.data(), dim_x) = xMin;
  for (int i = 0; i < N+1; ++i) {
    ubx_.insert(ubx_.end(), x_max.begin(), x_max.end());
    lbx_.insert(lbx_.end(), x_min.begin(), x_min.end());
  }

  // [2] Controls (u_opts)
  std::vector<T> u_max(dim_u), u_min(dim_u);
  Vec7<T>::Map(u_max.data(), dim_u) = uMax;   // DM (vector) <= Eigen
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
void dynMPC<T>::setSolver_() {
  // Make (X, U) one column (vector)
  casadi::SX x_ca = casadi::SX::vertcat({ casadi::SX::reshape(x_opts_, -1, 1),
                                          casadi::SX::reshape(u_opts_, -1, 1) });
  // Make (x0, Xref, x_eq, u_eq, ...) one column (vector)
  casadi::SX p_ca;
  if (isJointSpace_) {
    p_ca = casadi::SX::vertcat({casadi::SX::reshape(x0_ca_, -1, 1),
                                casadi::SX::reshape(x_refs_, -1, 1) });
  } else {
    p_ca = casadi::SX::vertcat({casadi::SX::reshape(x0_ca_, -1, 1),
                                casadi::SX::reshape(J0_ca_, -1, 1),
                                casadi::SX::reshape(Vb_refs_, -1, 1) });
  }
  if (isLinearized_) {
    p_ca = casadi::SX::vertcat({p_ca,
                                casadi::SX::reshape(x_eqs_, -1, 1),
                                casadi::SX::reshape(u_eqs_, -1, 1) });
  }
  solver_ = setCasADiSolver<casadi::SX>(x_ca, obj_, p_ca, g_, "IPOPT", "dynMPC");
}


/*!
 * Set trajectory before loop (once)
 * @param ref : whole reference trajectory
 */
template <typename T>
void dynMPC<T>::setJointTraj(const std::vector<Vec7<T>>& ref) {
  const size_t num = ref.size();
  Vec14<T> qv;  Vec7<T> v;

  joint_traj_.clear();
  for (size_t i = 0; i < num; ++i) {
    if ( i == num-1 ) {
      v.setZero();    // last element
    } else {
      v = (ref[i+1] - ref[i]) / dtMPC;
    }
    
    qv << ref[i], v;  // (q_ref, v_ref)
    joint_traj_.push_back(qv);
  }
}


/*!
 * Update parameters before solving MPC (loop)
 * @param iter : mpc iteration
 * @param q, v : joint measurement
 */
template <typename T>
void dynMPC<T>::updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) {
  // Initial state
  Vec14<T> init_state;  init_state << q, v;
  x0_.resize(dim_x);  Vec14<T>::Map(x0_.data(), dim_x) = init_state;
  
  if (isJointSpace_) {
    // Slice reference trajectory
    sliceTrajectory<Vec14<T>>(iter, N, joint_traj_, sliced_joint_traj_);

    // Reference trajectory (std::vector <= Eigen)
    xref_trajs_.clear();
    std::vector<T> xi(dim_x);
    for (int i = 0; i < N+1; ++i) {
      Vec14<T>::Map(xi.data(), dim_x) = sliced_joint_traj_[i];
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
 * @return : joint torque (7x1)
 */
template <typename T>
Vec7<T> dynMPC<T>::runSolver() {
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

  // Equilibrium point
  if (isLinearized_) {
    static bool firstRun = true;
    if (firstRun) {
      firstRun = false;
      Vec14<T> xeq = Vec14<T>::Map(x0_.data(), dim_x);
      Vec7<T> ueq = this->robot_.gravityVector(xeq.head(7));  // quasiStatic
      std::vector<T> u0(dim_u);  Vec7<T>::Map(u0.data(), dim_u) = ueq;
      
      std::vector<T> x_points, u_points;
      for (int i = 0; i < N+1; ++i)
        x_points.insert(x_points.end(), x0_.begin(), x0_.end());
      for (int i = 0; i < N; ++i)
        u_points.insert(u_points.end(), u0.begin(), u0.end()); 
      param.insert(param.end(), x_points.begin(), x_points.end());  // initial state
      param.insert(param.end(), u_points.begin(), u_points.end());

    } else {
      param.insert(param.end(), x_inits_.begin(), x_inits_.end());  // last solution
      param.insert(param.end(), u_inits_.begin(), u_inits_.end());
    } // firstRun
  } // isLinearized_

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
void dynMPC<T>::updateResult(bool isLog) {
  const int& dof = this->robot_.dof;

  for (int i = 0; i < dof; ++i) {
    // [1] Desired joint command
    this->data_->cmd.q[i] = result_x_[dim_x + i];        // 2nd group
    this->data_->cmd.v[i] = result_x_[dim_x + dof + i];  // 2nd group
    this->data_->cmd.tau[i] = result_u_[i];        // 1st group

    // [2] Current joint measurement
    this->data_->data.q[i] = result_x_[i];         // 1st group
    this->data_->data.v[i] = result_x_[dof + i];   // 1st group
  }
  
  if (isLog) {
    // [3] Predicted states
    this->data_->predict.clear();
    std::vector<T> x(dim_x); Vec14<T> xVec;
    for (int i = 0; i < N+1; ++i) {
      // Slice (Eigen <= std::vector)
      x.assign(result_x_.begin() + dim_x*i, result_x_.begin() + dim_x*(i+1));
      xVec = Vec14<T>::Map(x.data(), dim_x);

      this->data_->predict.push_back( xVec.head(dof) );
    }
  }
}


template class dynMPC<double>;

}  // namespace nlpSolver
