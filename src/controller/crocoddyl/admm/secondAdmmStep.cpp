/*! 
 * @file secondAdmmStep.cpp
 * @brief Second step of ADMM-based MPC (kinematics)
 *
 * The 2nd ADMM step guarantees robot safety during manipulation,
 * which is formulated as
 *    min ||M*y_{k+1} - z + λ_{k}/σ||^2
 *    s.t.
 *        x_min <= x <= x_max
 *        u_min <= u <= u_max
 *        d_min <= d = d0 + nT*J*(q-q0)
 * where x = q is a 7x1 vector; u = tau is a 7x1 vector.
 * 
 * Cost function: joint space
 * Solver: qpOASES (CasADi)
 */

#include "secondAdmmStep.h"

/*!
 * Constructor
 */
template <typename T>
secondAdmmStep<T>::secondAdmmStep(robotModel& robot, T dt, int horizon)
    : robot_(robot), dtMPC(dt), N(horizon) {
  // Dimension of state and control
  dim_x = robot_.dof;
  dim_u = robot_.dof;

  // Limit of state and control
  // xMax << robot_.max_range, robot_.velocity_limit;
  // xMin << robot_.min_range, (- robot_.velocity_limit);
  xMax << robot_.max_range;
  xMin << robot_.min_range;
  uMax << robot_.torque_limit;
  uMin << (- robot_.torque_limit);

  // Min distance (m)
  dMin1 = 0.02;
  dMin2 = 0.1;
}


/*!
 * Initialize MPC (once)
 * @param sigma : penalty weight of consistency.
 * @param obstacles : obstacles in the environment
 */
template <typename T>
bool secondAdmmStep<T>::initSecondStep(T sigma, const pinObstacles& obstacles) {
  // QP has no need for initial guess
  
  // Consistency
  sigma_ = sigma;   // scalar penalty for consistency constraints

  // Collision model (default is false)
  if (!obstacles.empty()) {
    isObstacle_ = true;
    
    collisionModel_ = std::make_shared<collisionModel<T>>(robot_);
    collisionModel_->addObstacles(obstacles, false, false);   // no self collisions; no print
    nPair = collisionModel_->getNumPairs();   // nPair = nLink * obstacles
    nLink = collisionModel_->getNumLinks();
    distList_.assign(nLink, 0.);
    std::cout << "[ADMM_2_Kin] Num of obstalces = [" << nPair/nLink << "]" << std::endl;
  }

  /* --------------------------- CasADi --------------------------- */
  // State & control variables; Parameters (consistency)
  x_opts_ = casadi::SX::sym("x", dim_x);
  x_consist_ = casadi::SX::sym("x_c", dim_x);

  // Parameters (initial state / current state)
  x0_ca_ = casadi::SX::sym("x_0", dim_x);

  // Parameters (obstacle avoidance)
  if (isObstacle_) {
    dists_ca_ = casadi::SX::sym("d0", nPair);               // current distance
    grads_ca_ = casadi::SX::sym("grad", robot_.dof, nPair); // normal vector * point Jacobian
  }

  // Set cost function, constraints, solver settings
  setCost_();
  setEqualityConstraint_();
  setInEqualityConstraint_();
  setSolver_();

  std::cout << "[ADMM_2_Kin] Formulate the 2nd step. Solver = [qpOASES]." << std::endl;
  return true;
}


/*!
 * Cost function
 */
template <typename T>
void secondAdmmStep<T>::setCost_() {
  obj_ = 0.;
  casadi::SX x_errs = x_opts_ - x_consist_;

  // State (+ Control)
  obj_ += casadi::SX::mtimes( x_errs.T(), x_errs );
}


/*!
 * Equality constraints (safety)
 */
template <typename T>
void secondAdmmStep<T>::setEqualityConstraint_() {
  // [1] Collision constraints
  if (isObstacle_) {
    // Joint error: q_err = q_{j+1} - q0 = v_{j} * Δt * (j+1)
    casadi::SX q_err = x_opts_ - x0_ca_;

    // Compute signed distance function (SDF): obstacle 1 (1-10), obstacle 2 (11-20), ...
    // *  gradient = n^T * Jacobian
    // *  d = d0 + gradient * (q - q0)
    casadi::SX distance;
    for (int i = 0; i < nPair; ++i) {
      distance = dists_ca_(i) + casadi::SX::mtimes( grads_ca_(all, i).T(), q_err );
      g_ = casadi::SX::vertcat( {g_, distance} );
    }

    // Bound
    std::vector<T> d_max, d_min;
    d_max.assign(nPair, casadi::inf);
    d_min.assign(nPair, dMin1);   // min distance 1

    ubg_.insert(ubg_.end(), d_max.begin(), d_max.end());
    lbg_.insert(lbg_.end(), d_min.begin(), d_min.end());
  }
  std::cout << "[ADMM_2_Kin] Num of lbg <= g(x,p) <= ubg : " << g_.size() << std::endl;
  // 10 = 10*N*obs (N = 10, obs = 1)
}


/*!
 * Inequality constraints (state limit, control limit)
 */
template <typename T>
void secondAdmmStep<T>::setInEqualityConstraint_() {
  ubx_.clear();
  lbx_.clear();
  
  // [1] States (x_opts)
  std::vector<T> x_max(dim_x), x_min(dim_x);
  Vec7<T>::Map(x_max.data(), dim_x) = xMax;  // DM (vector) <= Eigen
  Vec7<T>::Map(x_min.data(), dim_x) = xMin;

  ubx_.insert(ubx_.end(), x_max.begin(), x_max.end());
  lbx_.insert(lbx_.end(), x_min.begin(), x_min.end());
}


/*!
 * Solver settings
 * @note : casadi::SX::reshape is different, 1st column, 2nd column, ...
 */
template <typename T>
void secondAdmmStep<T>::setSolver_() {
  // Make (X, U) one column (vector)
  casadi::SX x_ca = casadi::SX::reshape(x_opts_, -1, 1);
  
  // Make (Xconsist, distance, ...) one column (vector)
  casadi::SX p_ca;
  p_ca = casadi::SX::vertcat({casadi::SX::reshape(x0_ca_, -1, 1),
                              casadi::SX::reshape(x_consist_, -1, 1) });
  
  if (isObstacle_) 
  p_ca = casadi::SX::vertcat({p_ca,
                              casadi::SX::reshape(dists_ca_, -1, 1),
                              casadi::SX::reshape(grads_ca_, -1, 1) });

  solver_ = setCasADiSolver<casadi::SX>(x_ca, obj_, p_ca, g_, "qpOASES", "ADMM_2_Kin");
}


/*!
 * Update parameters before solving (inner loop)
 * @param q, v : joint measurement
 */
template <typename T>
void secondAdmmStep<T>::updateParam(const Vec7<T>& q, const Vec7<T>& v) {
  // Initial state
  x0_.resize(dim_x);  Vec7<T>::Map(x0_.data(), dim_x) = q;

  // Obstacle avoidance
  std::vector<Vec3<T>> norms;
  std::vector<Mat67<T>> Jacobians;
  if (isObstacle_) {
    collisionModel_->computeSDF(q, distList_, norms, Jacobians);

    // List of normal vectors (3x1), 10n pcs (std::vector <= Eigen)
    // List of Jacobian matrix (3x7), 10n pcs (std::vector <= Eigen)
    std::vector<T> gi(7);
    gradList_.clear();
    for (size_t i = 0; i < norms.size(); ++i) {
      Vec7<T>::Map(gi.data(), 7) = norms[i].transpose() * Jacobians[i].topRows(3);
      gradList_.insert(gradList_.end(), gi.begin(), gi.end());
    }
  }
}


/*!
 * Run the 2nd step of ADMM (inner loop)=> z_{k+1}
 */
template <typename T>
void secondAdmmStep<T>::runSecondStep(size_t iter, const DMat<T>& yMat, const DMat<T>& lamMat) {
  // Update the consistency
  DMat<T> zMat = yMat + lamMat/sigma_;  // [x; u] = z = M*y_{k+1} + λ_{k}/σ
  
  /* ------------------------- X ------------------------- */
  std::vector<Vec7<T>> qVecList(N+1); std::vector<T> q(dim_x);
  for (int i = 0; i < N+1; ++i) {
    std::vector<T> param;  std::vector<T> x(dim_x);

    // Set parameters for reference
    param.insert(param.end(), x0_.begin(), x0_.end());
    Vec7<T>::Map(x.data(), dim_x) = zMat.block(0, i, dim_x, 1);
    param.insert(param.end(), x.begin(), x.end());

    // Obstacle avoidance
    if (isObstacle_) {
      param.insert(param.end(), distList_.begin(), distList_.end());
      param.insert(param.end(), gradList_.begin(), gradList_.end());  
    }

    // Solve the NLP
    casadi::DMDict arg = {{"p", param},
                          {"lbx", lbx_},   {"ubx", ubx_},
                          {"lbg", lbg_},   {"ubg", ubg_}};
    // Timer t1;
    std::map<std::string, casadi::DM> result = solver_(arg);
    // std::cout << "[ADMM_2_Kin] every step (sec): " << t1.getSeconds() << std::endl;
    std::vector<T> result_all(result.at("x"));

    // Obtain decision variables: states & controls
    q.assign( result_all.begin(), result_all.begin() + dim_x );
    qVecList[i] = Vec7<T>::Map(q.data(), dim_x);       // 0, 1, 2, ... N
  }

  // Joint velocity
  result_xVec_.clear();  Vec14<T> xVec;  Vec7<T> vVec;
  for (int i = 0; i < N+1; ++i) {
    if (i < N)  vVec = (qVecList[i+1] - qVecList[i]) / dtMPC; // 0, 1, 2, ... N-1, (N = N-1)
    xVec << qVecList[i], vVec;
    result_xVec_.push_back(xVec);
  }

  /* ------------------------- U ------------------------- */
  result_uVec_.clear();
  for (int i = 0; i < N; ++i) {
    Vec7<T> uVec = zMat.block(dim_x*2, i, dim_u, 1);  // NOTE dim_x*2
    uVec = uVec.cwiseMin(uMax).cwiseMax(uMin);        // clamp in [uMin, uMax]
    result_uVec_.push_back(uVec);
  }
}


template class secondAdmmStep<double>;
