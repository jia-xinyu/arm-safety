/*! 
 * @file safeTaskMPC.cpp
 * @brief Kin/Dyn-based Model Predictive Control (MPC) - [Planning]
 *
 * Compared to "kinMPC" and "dynMPC", this file introduces:
 * 1) Obstacle avoidance capability
 * 2) Unified formulation of kinematics and dynamics
 * 3) Repulsive region design when approaching obstacles
 * 4) Support for two shooting methods: single and multiple
 * 
 * The optimization problem is formulated as a nonlinear program (NLP):
 *    min ||Vb_ref - Jb*(q-q0))||^2_Qef + ||v||^2_Qsf + sum^{N-1}_{i=0} 
 *        ||Vb_ref - Jb*(q-q0))||^2_Qe + ||v||^2_Qs + ||u||^2_R 
 *    s.t.
 *        dx = f(x, u)
 *        x_min <= x <= x_max
 *        u_min <= u <= u_max
 *        d_min <= d = d0 + nT*J*(q-q0)
 * where x = (q, v) is a 14x1 vector; u = acc or tau is a 7x1 vector;
 *       Vb_ref = T0 ㊀ T_ref = log(T0^-1 * T_ref); T0 = FK(q0).
 * 
 * Cost function: task space
 * System model: 2nd-order kinematics/dynamics (linearized)
 * Solver: IPOPT (CasADi)
 */

#include "safeTaskMPC.h"

#define MULTI_SHOOT 1   // 1 - multiple (default); 0 - single

namespace nlpSolver {

/*!
 * Constructor
 */
template <typename T>
safeTaskMPC<T>::safeTaskMPC(robotModel& robot, const solverConfig<T>& config, 
                            const pinObstacles& obstacles, bool isDynModel)
    : solverBase<T>(robot, config), obstacles_(obstacles), isDynModel_(isDynModel) {
  N = config.N;
  dtMPC = config.dt;

  // Dimension of state and control
  dim_x = robot.dof * 2;
  dim_u = robot.dof;

  // Limit of state and control
  xMax << robot.max_range, robot.velocity_limit;
  xMin << robot.min_range, (- robot.velocity_limit);
  uMax.resize(robot.dof);
  uMin.resize(robot.dof);
  
  if (isDynModel_) {
    uMax << robot.torque_limit;
    uMin << (- robot.torque_limit);
  } else {
    uMax << robot.acceleration_limit;
    uMin << (- robot.acceleration_limit);
  }

  // Min distance (m)
  dMin1 = 0.02;
  dMin2 = 0.1;
}


/*!
 * Initialize MPC (once)
 */
template <typename T>
bool safeTaskMPC<T>::initSolver() {
  // Initialize states & controls over the horizon
  x_inits_.assign((N+1)*dim_x, 0.);
  u_inits_.assign(N*dim_u, 0.);
  result_x_.assign((N+1)*dim_x, 0.);
  result_u_.assign(N*dim_u, 0.);

  // Collision model (default is false)
  if (!obstacles_.empty()) {
    if (this->config_.Kshape > 1e-4) {
      isReplusive_ = true;
      repData_.Kshape = this->config_.Kshape;
      repData_.Kstiff = this->config_.Kstiff; 
      repData_.isFullPose = this->config_.isFullPose;
    }
    
    isObstacle_ = true;
    this->data_->collision = std::make_shared<collisionModel<T>>(this->robot_);
    this->data_->collision->addObstacles(obstacles_, false, false); // no self collisions; no print
    nPair = this->data_->collision->getNumPairs();  // nPair = nLink * obstacles
    nLink = this->data_->collision->getNumLinks();
    distList_.assign(nLink, 0.);
    std::cout << "[safeTaskMPC] Num of obstalces = [" << nPair/nLink << "]" << std::endl;
  }

  /* --------------------------- CasADi --------------------------- */
  // State & control variables
  x_opts_ = casadi::SX::sym("x", dim_x, N+1);  // 0, 1, ..., N-1, N
  u_opts_ = casadi::SX::sym("u", dim_u, N);    // 0, 1, ..., N-1
  
  // Parameters (initial state / current state)
  x0_ca_ = casadi::SX::sym("x_0", dim_x);
  
  // Parameters (EE position & orientation)
  J0_ca_ = casadi::SX::sym("Jb", 6, this->robot_.dof);  // Jacobian matrix (in body frame)
  Vb_refs_ = casadi::SX::sym("Vb", 6, N+1);             // EE target pose (in body frame)

  // Parameters (obstacle avoidance)
  if (isObstacle_) {
    dists_ca_ = casadi::SX::sym("d0", nPair);                     // current distance
    grads_ca_ = casadi::SX::sym("grad", this->robot_.dof, nPair); // normal vector * point Jacobian
  }
  if (isReplusive_) {
    dampVec_ca_ = casadi::SX::sym("damp", this->robot_.dof);  // Nt * pinv(Ji) * norm * k (7x1)
    gradMin_ca_ = casadi::SX::sym("grad", this->robot_.dof);  // gradient of the closest link
    distMin_ca_ = casadi::SX::sym("dist");  // distance of the closest link
    relax_ca_ = casadi::SX::sym("relax");   // goal relaxation coefficient
  }

  // Symbolic state space equation
  if (isDynModel_) {
    state_space_func_ = this->robot_.discreteDynamics(dtMPC, true); // linearization
    x_eqs_ = casadi::SX::sym("x_eq_", dim_x, N+1);
    u_eqs_ = casadi::SX::sym("u_eq_", dim_u, N);
    std::cout << "[safeTaskMPC] -----> Dynamics <-----" << std::endl;
  } else {
    state_space_func_ = this->robot_.discreteKinematics(dtMPC, 2);  // 2nd order
    std::cout << "[safeTaskMPC] -----> Kinematics <-----" << std::endl;
  }

  // Set cost function, constraints, solver settings
  setCost_( this->config_.Qe, this->config_.Qs, this->config_.R,
            this->config_.Qef, this->config_.Qsf);
  setEqualityConstraint_();
  setInEqualityConstraint_();
  setSolver_();

  #if MULTI_SHOOT
  std::cout << "[safeTaskMPC] Formulate [multiple shooting] MPC. Horizon = [" << N 
            << "], dt = [" << dtMPC << "]" << std::endl;
  #else
  std::cout << "[safeTaskMPC] Formulate [single shooting] MPC. Horizon = [" << N 
            << "], dt = [" << dtMPC << "]" << std::endl;
  #endif

  return true;
}


/*!
 * Cost function
 * @param Qe  : weight of EE pose
 * @param Qs  : weight of smoothness
 * @param R   : weight of control input
 * @param Qef : terminal weight of EE pose
 * @param Qsf : terminal weight of smoothness
 */
template <typename T>
void safeTaskMPC<T>::setCost_(const Vec6<T>& Qe, T Qs, T R, const Vec6<T>& Qef, T Qsf) {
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

  // [Novelty] ori: 1 -> 0 when approaching obstacles
  if (isReplusive_) {
  for(int i = 3; i < 6; ++i) {
    Qe_ca(i, i) = Qe[i] * relax_ca_;
    Qef_ca(i, i) = Qef[i] * relax_ca_;
  }}

  #if MULTI_SHOOT
  #else
  // [1] Initial state
  x_opts_(all, 0) = x0_ca_;

  // [2] Single shooting method
  for (int i = 0; i < N; ++i) {
    if (isDynModel_) {
      x_opts_(all, i+1) = state_space_func_(casadi::SXVector {x_opts_(all, i), u_opts_(all, i), x_eqs_(all, i), u_eqs_(all, i)}).at(0);
    } else {
      x_opts_(all, i+1) = state_space_func_(casadi::SXVector {x_opts_(all, i), u_opts_(all, i)}).at(0);
    }
  }
  #endif

  // Cost function
  obj_ = 0.;
  for (int i = 0; i < N+1; ++i) {
    casadi::SX q_opt = x_opts_(casadi::Slice(0, 7), i);
    casadi::SX v_opt = x_opts_(casadi::Slice(7, 14), i);

    // EE pose error = Vb_ref - Jb*(x-x0)
    casadi::SX pose_err = Vb_refs_(all, i) - casadi::SX::mtimes(J0_ca_, (q_opt - x0_ca_(casadi::Slice(0, 7))));

    // [Novelty] Replusion in obstacle avoidance (trigged by a collision pair)
    // If d >= d2, relax = 0; d < d2, predicitve replusive force over horizon
    casadi::SX L_rep = 0;
    if (isReplusive_) {
      // Link [idx]
      casadi::SX dist = distMin_ca_ + casadi::SX::mtimes( gradMin_ca_.T(), v_opt * dtMPC * (i+1) );

      // vAll = vel + vRep = Ji * v_{j} + norm * K * (d2 - d)
      // cost = Nt*(v_{j} - pinv(Ji)*vAll) = - (Nt*pinv(Ji)*norm*K) * (d2 - d)
      casadi::SX temp = - dampVec_ca_ * (dMin2 - dist);
      L_rep = casadi::SX::mtimes( temp.T(), temp );
    }

    if (i < N) {
      obj_ += casadi::SX::mtimes( casadi::SX::mtimes( pose_err.T(), Qe_ca ), pose_err )
           +  casadi::SX::mtimes( casadi::SX::mtimes( v_opt.T(), Qs_ca ), v_opt ) + 0.01 * L_rep
           +  casadi::SX::mtimes( casadi::SX::mtimes( u_opts_(all, i).T(), R_ca ), u_opts_(all, i) );
    } else {
      obj_ += casadi::SX::mtimes( casadi::SX::mtimes( pose_err.T(), Qef_ca ), pose_err )
           +  casadi::SX::mtimes( casadi::SX::mtimes( v_opt.T(), Qsf_ca ), v_opt );
    }
  }
}


/*!
 * Equality constraints (initial state, dynamics equation, safety)
 */
template <typename T>
void safeTaskMPC<T>::setEqualityConstraint_() {
  #if MULTI_SHOOT
  // [1] Initial state
  g_ = x_opts_(all, 0) - x0_ca_;

  // [2] Multiple shooting method
  casadi::SX x_next;
  for (int i = 0; i < N; ++i) {
    if (isDynModel_) {
      x_next = state_space_func_(casadi::SXVector {x_opts_(all, i), u_opts_(all, i), x_eqs_(all, i), u_eqs_(all, i)}).at(0);
    } else {
      x_next = state_space_func_(casadi::SXVector {x_opts_(all, i), u_opts_(all, i)}).at(0);
    }

    g_ = casadi::SX::vertcat( {g_, x_opts_(all, i+1) - x_next} );
  }

  // Upper bound & Lower bound (zero vector)
  ubg_.assign(dim_x*(N+1), 0.);
  lbg_.assign(dim_x*(N+1), 0.);
  #endif


  // [3] Obstacle avoidance
  if (isObstacle_) {
    for (int j = 0; j < N; ++j) {
      // Joint error: q_err = q_{j+1} - q0 = v_{j} * Δt * (j+1)
      // casadi::SX q_err = x_opts_(casadi::Slice(0, 7), j+1) - x0_ca_(casadi::Slice(0, 7));
      casadi::SX q_err = x_opts_(casadi::Slice(7, 14), j) * dtMPC * (j+1);

      // Compute signed distance function (SDF): obstacle 1 (1-10), obstacle 2 (11-20), ...
      // *  gradient = n^T * Jacobian
      // *  d = d0 + gradient * (q - q0)
      casadi::SX distance;
      for (int i = 0; i < nPair; ++i) {
        distance = dists_ca_(i) + casadi::SX::mtimes( grads_ca_(all, i).T(), q_err );
        g_ = casadi::SX::vertcat( {g_, distance} );
      }
    }
    // Bound
    std::vector<T> d_max, d_min;
    d_max.assign(nPair * N, casadi::inf);
    d_min.assign(nPair * N, dMin1);   // min distance 1

    ubg_.insert(ubg_.end(), d_max.begin(), d_max.end());
    lbg_.insert(lbg_.end(), d_min.begin(), d_min.end());
  }
}


/*!
 * Inequality constraints (state limit, control limit)
 */
template <typename T>
void safeTaskMPC<T>::setInEqualityConstraint_() {
  ubx_.clear();
  lbx_.clear();
  
  // [1] States (x_opts)
  std::vector<T> x_max(dim_x), x_min(dim_x);
  Vec14<T>::Map(x_max.data(), dim_x) = xMax;  // DM (vector) <= Eigen
  Vec14<T>::Map(x_min.data(), dim_x) = xMin;
  #if MULTI_SHOOT
  for (int i = 0; i < N+1; ++i) {
    ubx_.insert(ubx_.end(), x_max.begin(), x_max.end());
    lbx_.insert(lbx_.end(), x_min.begin(), x_min.end());
  }
  #else
  // Single shooting method
  for (int i = 0; i < N+1; ++i) {
    g_ = casadi::SX::vertcat( {g_, x_opts_(all, i)} );
    ubg_.insert(ubg_.end(), x_max.begin(), x_max.end());
    lbg_.insert(lbg_.end(), x_min.begin(), x_min.end());
  }
  #endif

  // [2] Controls (u_opts)
  std::vector<T> u_max(dim_u), u_min(dim_u);
  Vec7<T>::Map(u_max.data(), dim_u) = uMax;  // DM (vector) <= Eigen
  Vec7<T>::Map(u_min.data(), dim_u) = uMin;
  for (int i = 0; i < N; ++i) {
    ubx_.insert(ubx_.end(), u_max.begin(), u_max.end());
    lbx_.insert(lbx_.end(), u_min.begin(), u_min.end());
  }

  std::cout << "[safeTaskMPC] Num of lbg <= g(x,p) <= ubg : " << g_.size() << std::endl;
  // 254 = 14*(N+1) + 10*N*obs (N = 10, obs = 1)
}


/*!
 * Solver settings
 * @note : casadi::SX::reshape is different, 1st column, 2nd column, ...
 */
template <typename T>
void safeTaskMPC<T>::setSolver_() {
  // Make (X, U) one column (vector)
  #if MULTI_SHOOT
  casadi::SX x_ca = casadi::SX::vertcat({ casadi::SX::reshape(x_opts_, -1, 1),
                                          casadi::SX::reshape(u_opts_, -1, 1) });
  #else
  casadi::SX x_ca = casadi::SX::reshape(u_opts_, -1, 1);
  #endif
  
  // Make (x0, Xref, x_eq, u_eq, ...) one column (vector)
  casadi::SX p_ca;
  p_ca = casadi::SX::vertcat({casadi::SX::reshape(x0_ca_, -1, 1),
                              casadi::SX::reshape(J0_ca_, -1, 1),
                              casadi::SX::reshape(Vb_refs_, -1, 1) });
  if (isDynModel_)
  p_ca = casadi::SX::vertcat({p_ca,
                              casadi::SX::reshape(x_eqs_, -1, 1),
                              casadi::SX::reshape(u_eqs_, -1, 1) });
  if (isObstacle_)
  p_ca = casadi::SX::vertcat({p_ca,
                              casadi::SX::reshape(dists_ca_, -1, 1),
                              casadi::SX::reshape(grads_ca_, -1, 1) });
  if (isReplusive_)
  p_ca = casadi::SX::vertcat({p_ca, casadi::SX::reshape(dampVec_ca_, -1, 1), 
                                    casadi::SX::reshape(gradMin_ca_, -1, 1), distMin_ca_, relax_ca_});

  solver_ = setCasADiSolver<casadi::SX>(x_ca, obj_, p_ca, g_, "IPOPT", "safeTaskMPC");
}


/*!
 * Update parameters before solving MPC (loop)
 * @param iter : mpc iteration
 * @param q, v : joint measurement
 */
template <typename T>
void safeTaskMPC<T>::updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) {
  /* ----------------- Initial state (std::vector <= Eigen) ----------------- */
  Vec14<T> init_state;  init_state << q, v;
  x0_.resize(dim_x);  Vec14<T>::Map(x0_.data(), dim_x) = init_state;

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
  
  /* --------------------- Reference trajectory (Sliced) --------------------- */
  sliceTrajectory<SE3>(iter, N, this->task_traj_, this->sliced_traj_);

  // Reference trajectory (std::vector <= Eigen)
  Vb_trajs_.clear();
  std::vector<T> pi(6);
  for (int i = 0; i < N+1; ++i) {
    Vec6<T>::Map(pi.data(), 6) = pinocchio::log6(SE3_0.actInv(this->sliced_traj_[i])).toVector();
    Vb_trajs_.insert(Vb_trajs_.end(), pi.begin(), pi.end());
  }

  /* ------------------------- Obstacle avoidance ------------------------- */
  std::vector<Vec3<T>> norms;
  std::vector<Mat67<T>> Jacobians;
  if (isObstacle_) {
    this->data_->collision->computeSDF(q, distList_, norms, Jacobians);

    // List of normal vectors (3x1), 10n pcs (std::vector <= Eigen)
    // List of Jacobian matrix (3x7), 10n pcs (std::vector <= Eigen)
    std::vector<T> gi(7);
    gradList_.clear();
    for (size_t i = 0; i < norms.size(); ++i) {
      Vec7<T>::Map(gi.data(), 7) = norms[i].transpose() * Jacobians[i].topRows(3);
      gradList_.insert(gradList_.end(), gi.begin(), gi.end());
    }

    // Replusion is consistent in horizon
    computeRepForce(distList_, norms, Jacobians, Jb, v, dMin1, dMin2, nLink, isReplusive_, repData_);
  }
}


/*!
 * Solve MPC in every step (loop, call updateParam() first)
 * @return : joint acceleration / joint torque (7x1)
 */
template <typename T>
Vec7<T> safeTaskMPC<T>::runSolver() {
  std::vector<T> param, init;

  // Set parameters for initial state and reference (same order as solver settings)
  param.insert(param.end(), x0_.begin(), x0_.end());
  param.insert(param.end(), J0_.begin(), J0_.end());
  param.insert(param.end(), Vb_trajs_.begin(), Vb_trajs_.end());

  // Set decision variables to initial guess (all 0 at intial)
  shiftHorizon<T>(result_x_, result_u_, dim_x, dim_u);
  x_inits_ = result_x_;   u_inits_ = result_u_;

  // Equilibrium point
  if (isDynModel_) {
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
  } // isDynModel_

  // Obstacle avoidance
  if (isObstacle_) {
    param.insert(param.end(), distList_.begin(), distList_.end());
    param.insert(param.end(), gradList_.begin(), gradList_.end());

    if (isReplusive_) {
      std::vector<T> damp_vec(7), grad_min(7);
      Vec7<T>::Map(damp_vec.data(), 7) = repData_.dampVec;
      Vec7<T>::Map(grad_min.data(), 7) = repData_.gradMin;
      param.insert(param.end(), damp_vec.begin(), damp_vec.end());
      param.insert(param.end(), grad_min.begin(), grad_min.end());
      param.push_back( repData_.distMin );
      param.push_back( repData_.relaxCoeff );
    } // isReplusive_
  } // isObstacle_
  
  #if MULTI_SHOOT
  init.insert(init.end(), x_inits_.begin(), x_inits_.end());
  init.insert(init.end(), u_inits_.begin(), u_inits_.end());
  #else
  init.insert(init.end(), u_inits_.begin(), u_inits_.end());
  #endif

  // Solve the NLP
  casadi::DMDict arg = {{"p", param},   {"x0", init},
                        {"lbx", lbx_},   {"ubx", ubx_},
                        {"lbg", lbg_},   {"ubg", ubg_}};
  Timer t1;
  std::map<std::string, casadi::DM> result = solver_(arg);
  this->data_->log.t_solve = t1.getSeconds();
  std::vector<T> result_all(result.at("x"));

  // Obtain decision variables: states & controls
  #if MULTI_SHOOT
  result_x_.assign( result_all.begin(),
                    result_all.begin() + (N+1)*dim_x);
  result_u_.assign( result_all.begin() + (N+1)*dim_x,
                    result_all.end());
  #else
  // Single shooting method
  result_u_.assign(result_all.begin(), result_all.end());
  result_x_.assign(x0_.begin(), x0_.end());
  std::vector<T>  q_tmp(x0_.begin(), x0_.begin()+7), 
                  v_tmp(x0_.end()-7, x0_.end()), u_tmp(7);
  for (int i = 0; i < N; ++i) {
    u_tmp.assign(result_u_.begin() + i*dim_u, result_u_.begin() + (i+1)*dim_u);
    // [TODO] if dynamics, acceleration <= torque
    
    // shooting - state space function (vector)
    for (int j = 0; j < dim_u; ++j) {
      q_tmp[j] += dtMPC * v_tmp[j];   // position <= velocity
      v_tmp[j] += dtMPC * u_tmp[j];   // velocity <= acceleration
    }
    result_x_.insert(result_x_.end(), q_tmp.begin(), q_tmp.end());
    result_x_.insert(result_x_.end(), v_tmp.begin(), v_tmp.end());
  }
  #endif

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
void safeTaskMPC<T>::updateResult(bool isLog) {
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

    // [4] Others
    if (isObstacle_) {
      this->data_->log.distances = distList_;
      this->data_->log.rep.idx = repData_.idx;
      this->data_->log.rep.distMin = repData_.distMin;
    }
    if (isReplusive_) {
      this->data_->log.rep.relaxCoeff = repData_.relaxCoeff;
      this->data_->log.rep.vRep = repData_.vRep;
    }
  }

  // [5] MPC attributes
  if (isObstacle_) this->data_->isObstacle = true;
  if (isReplusive_) this->data_->isReplusive = true; 
}


template class safeTaskMPC<double>;

}  // namespace nlpSolver
