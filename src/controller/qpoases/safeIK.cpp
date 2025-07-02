/*! 
 * @file safeIK.cpp
 * @brief Collision-free inverse kinematics (IK) solver
 *
 * This IK solver introduces the following features:
 * 1) Different weights for EE position and EE orientation
 * 2) Damped least squares (DLS) to avoid singularity
 * 3) Obstacle avoidance capability
 * 
 * The optimization problem is formulated as
 *    min f(x,p)
 *    s.t.
 *        lbx <= x <= ubx
 *        lbg <= g(x,p) <= ubg
 * 
 * which is transformed into a quadratic program (QP):
 *    min ||Jb(1:3)*v - pos||^2_Qv + ||Jb(4:6)*v - ori||^2_Qw + ||λ*v||^2
 *    s.t.
 *        q = q0 + v*dt
 *        v_min <= v <= v_max
 *        q_min <= q <= q_max
 *        d_min <= d = d0 + nT*J*(q-q0)
 * 
 * where the cost and constraints are required to be convex.
 * Initial guess is not required.
 * 
 * Solver: qpOASES (CasADi)
 */

#include "safeIK.h"

namespace qpSolver {

/*!
 * Constructor
 */
template <typename T>
safeIK<T>::safeIK(robotModel& robot, const solverConfig<T>& config, const pinObstacles& obstacles) 
    : solverBase<T>(robot, config), obstacles_(obstacles) {
  dtIK = config.dt;

  // Dimension of state and control
  dim_x = robot.dof;

  // Joint veloctiy & Joint angle
  qMax = robot.max_range; 
  qMin = robot.min_range; 
  vMax = robot.velocity_limit;
  vMin = (- robot.velocity_limit);

  // Min distance (m)
  dMin = 0.03;
}


/*!
 * Initialize IK (once)
 */
template <typename T>
bool safeIK<T>::initSolver() {
  // Collision model (default is false)
  if (!obstacles_.empty()) {
    isObstacle_ = true;
    
    this->data_->collision = std::make_unique<collisionModel<T>>(this->robot_);
    this->data_->collision->addObstacles(obstacles_, false, false); // no self collisions; no print
    nPair = this->data_->collision->getNumPairs();  // nPair = nLink * obstacles
    nLink = this->data_->collision->getNumLinks();
    distList_.assign(nLink, 0.);
    std::cout << "[safeIK] Num of obstalces = [" << nPair/nLink << "]" << std::endl;
  }

  /* --------------------------- CasADi --------------------------- */
  // Optimal variables
  x_opt_ = casadi::SX::sym("x", dim_x);       // joint vel

  // Parameters (main)
  q0_ca_ = casadi::SX::sym("q0", dim_x);      // current joint position
  J0_ca_ = casadi::SX::sym("Jb", 6, dim_x);   // Jacobian matrix (in body frame)
  Vb_ref_ = casadi::SX::sym("Vb", 6);         // EE target pose (in [actual] body frame)

  // Parameters (obstacle avoidance)
  if (isObstacle_) {
    dists_ca_ = casadi::SX::sym("d0", nPair);                     // current distance
    grads_ca_ = casadi::SX::sym("grad", this->robot_.dof, nPair); // normal vector * point Jacobian
  }

  // Set cost function, constraints, solver settings
  setCost_(this->config_.Qe, this->config_.Qs);
  setEqualityConstraint_();
  setInEqualityConstraint_();
  setSolver_();

  std::cout << "[safeIK] Formulate IK solver. dt = [" << dtIK << "]" << std::endl;
  return true;
}


/*!
 * Cost function (EE position & EE orientation)
 * @param Qe : weight of joint state
 * @param lambda : smoothness / damping
 */
template <typename T>
void safeIK<T>::setCost_(const Vec6<T>& Qe, double lambda) {
  // Weights
  casadi::DM Q_pos = casadi::DM::eye(3);
  casadi::DM Q_ori = casadi::DM::eye(3);
  for(int i = 0; i < 3; ++i) {
    Q_pos(i, i) = Qe[i];
    Q_ori(i, i) = Qe[3+i];
  }
  if (Qe[0] > Qe[3]) {
    std::cout << "[safeIK] [Priority] EE position > EE orientation" << std::endl;
  } else if (Qe[0] < Qe[3]) {
    std::cout << "[safeIK] [Priority] EE position < EE orientation" << std::endl;
  }

  // min ||Jb(1:3)*v - pos||^2_Qv + ||Jb(4:6)*v - ori||^2_Qw + ||λ*v||^2
  casadi::SX Vb = casadi::SX::mtimes(J0_ca_, x_opt_);
  casadi::SX pos_err = Vb(casadi::Slice(0,3)) - Vb_ref_(casadi::Slice(0,3));
  casadi::SX ori_err = Vb(casadi::Slice(3,6)) - Vb_ref_(casadi::Slice(3,6));

  obj_ = casadi::SX::mtimes( casadi::SX::mtimes( pos_err.T(), Q_pos), pos_err )
      + casadi::SX::mtimes( casadi::SX::mtimes( ori_err.T(), Q_ori), ori_err ) 
      + casadi::SX::mtimes( x_opt_.T(), x_opt_ ) * pow(lambda, 2);
}


/*!
 * Equality constraints (position limit, safety limit)
 */
template <typename T>
void safeIK<T>::setEqualityConstraint_() {
  ubg_.clear();
  lbg_.clear();
  
  // [1] Joint position
  g_ = q0_ca_ + x_opt_ * dtIK;

  // Bound
  std::vector<T> g_max(dim_x), g_min(dim_x);
  Vec7<T>::Map(g_max.data(), dim_x) = qMax;  // DM (vector) <= Eigen
  Vec7<T>::Map(g_min.data(), dim_x) = qMin;

  ubg_.insert(ubg_.end(), g_max.begin(), g_max.end());
  lbg_.insert(lbg_.end(), g_min.begin(), g_min.end());


  // [2] Obstacle avoidance
  if (isObstacle_) {
    // Joint error: q_err = q - q0 = v * Δt
    casadi::SX q_err = x_opt_ * dtIK;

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
    d_min.assign(nPair, dMin);    // min distance

    ubg_.insert(ubg_.end(), d_max.begin(), d_max.end());
    lbg_.insert(lbg_.end(), d_min.begin(), d_min.end());
  }

  std::cout << "[safeIK] Num of lbg <= g(x,p) <= ubg : " << g_.size() << std::endl;
  // 17 = 7 + 10*obs (obs = 1)
}


/*!
 * Inequality constraints (velocity limit)
 */
template <typename T>
void safeIK<T>::setInEqualityConstraint_() {
  ubx_.clear();
  lbx_.clear();

  // [1] Joint velocity
  std::vector<T> x_max(dim_x), x_min(dim_x);
  Vec7<T>::Map(x_max.data(), dim_x) = vMax;  // DM (vector) <= Eigen
  Vec7<T>::Map(x_min.data(), dim_x) = vMin;

  ubx_.insert(ubx_.end(), x_max.begin(), x_max.end());
  lbx_.insert(lbx_.end(), x_min.begin(), x_min.end());
}


/*!
 * Solver settings
 * @note : casadi::SX::reshape is different, 1st column, 2nd column, ...
 */
template <typename T>
void safeIK<T>::setSolver_() {

  // Make (q0, Vb, Jb, ...) one column (vector)
  casadi::SX p_ca;
  p_ca = casadi::SX::vertcat({casadi::SX::reshape(q0_ca_, -1, 1),
                              casadi::SX::reshape(J0_ca_, -1, 1),
                              casadi::SX::reshape(Vb_ref_, -1, 1) });
  if (isObstacle_)
  p_ca = casadi::SX::vertcat({p_ca,
                              casadi::SX::reshape(dists_ca_, -1, 1),
                              casadi::SX::reshape(grads_ca_, -1, 1) });

  solver_ = setCasADiSolver<casadi::SX>(x_opt_, obj_, p_ca, g_, "qpOASES", "safeIK");
}


/*!
 * Update parameters before solving IK
 * @param SE3_ref : EE configuration
 * @param q : previous joint position
 */
template <typename T>
void safeIK<T>::updateParam(const SE3& SE3_ref, const Vec7<T>& q) {
  /* ----------------- Initial state (std::vector <= Eigen) ----------------- */
  q0_.resize(dim_x);  Vec7<T>::Map(q0_.data(), dim_x) = q;

  // EE pose
  SE3 SE3_0 = this->robot_.forwardKinematics(q);

  // Jacobian in body frame
  Mat67<T> Jb = this->robot_.computeJacobianLocal(q);
  std::vector<T> Ji(6);
  J0_.clear();
  for (int i = 0; i < dim_x; ++i) {
    Vec6<T>::Map(Ji.data(), 6) = Jb.col(i);
    J0_.insert(J0_.end(), Ji.begin(), Ji.end());
  }

  /* ---------------------------- EE velocity ---------------------------- */
  // (SE3^-1 * SE3_ref) /dt, here is velocity, different from "robotModel::inverseKinematics()"
  Vb_.resize(6);
  Vec6<T>::Map(Vb_.data(), 6) = pinocchio::log6(SE3_0.actInv(SE3_ref)).toVector() / dtIK;

  /* ------------------------- Obstacle avoidance ------------------------- */
  std::vector<Vec3<T>> norms;
  std::vector<Mat67<T>> Jacobians;
  if (isObstacle_) {
    this->data_->collision->computeSDF(q, distList_, norms, Jacobians);

    // List of norm vectors (3x1), 10n pcs (std::vector <= Eigen)
    // List of Jacobian matrix (3x7), 10n pcs (std::vector <= Eigen)
    std::vector<T> gi(7);
    gradList_.clear();
    for (size_t i = 0; i < norms.size(); ++i) {
      Vec7<T>::Map(gi.data(), 7) = norms[i].transpose() * Jacobians[i].topRows(3);
      gradList_.insert(gradList_.end(), gi.begin(), gi.end());
    }
  }
}

template <typename T>
void safeIK<T>::updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) {
  updateParam(this->task_traj_[iter], q);
  (void)v;
}


/*!
 * Solve inverse kinematics (call updateParam() first)
 * @return : joint position (7x1)
 */
template <typename T>
Vec7<T> safeIK<T>::runSolver() {
  std::vector<T> param;
  
  param.insert(param.end(), q0_.begin(), q0_.end());
  param.insert(param.end(), J0_.begin(), J0_.end());
  param.insert(param.end(), Vb_.begin(), Vb_.end());

  if (isObstacle_) {
  param.insert(param.end(), distList_.begin(), distList_.end());
  param.insert(param.end(), gradList_.begin(), gradList_.end());
  }

  // Solve the QP
  casadi::DMDict arg = {{"p", param},
                        {"lbx", lbx_},   {"ubx", ubx_},
                        {"lbg", lbg_},   {"ubg", ubg_}};
  Timer t1;
  std::map<std::string, casadi::DM> result = solver_(arg);
  this->data_->log.t_solve = t1.getSeconds();
  std::vector<T> result_all(result.at("x"));

  vDes_ = Vec7<T>::Map(result_all.data(), dim_x);
  qData_ = Vec7<T>::Map(q0_.data(), dim_x);
  qDes_ = qData_ + vDes_ * dtIK;
  
  return qDes_;
}


/*!
 * Log commands and measurements in the computation
 */
template <typename T>
void safeIK<T>::updateResult(bool isLog) {

  // [1] Desired joint command
  this->data_->cmd.q = qDes_;
  this->data_->cmd.v = vDes_;

  // [2] Current joint measurement
  this->data_->data.q = qData_;

  // [3] Others
  if (isLog) {
    if (isObstacle_) this->data_->log.distances = distList_;
  }
  // [4] IK attributes
  if (isObstacle_) this->data_->isObstacle = true;
}


template class safeIK<double>;

}  // namespace qpSolver
