/*!
 * @file safeQP.cpp
 * @brief Collision-free inverse kinematics (IK) solver
 *
 * This IK solver introduces the following features:
 * 1) Different weights for EE position and EE orientation
 * 2) Damped least squares (DLS) to avoid singularity
 * 3) Obstacle avoidance capability
 *
 * The optimization problem is formulated as
 *    min 0.5 * x' H x + g' x
 *    s.t.
 *        lbA ≤ A x ≤ ubA
 *        lbx ≤  x  ≤ ubx
 * 
 * which is transformed into a quadratic program (QP):
 *    min ||Jb*v - Vb||^2_Q + ||λ*v||^2
 *    s.t.
 *        q = q0 + v*dt
 *        v_min <= v <= v_max
 *        q_min <= q <= q_max
 *        d_min <= d = d0 + nT*J*(q-q0)
 * 
 * where the cost and constraints are required to be convex.
 * Initial guess is not required.
 *
 * Solver: qpOASES
 */

#include "safeQP.h"

namespace qpSolver {

/*!
 * Constructor
 */
template <typename T>
safeQP<T>::safeQP(robotModel& robot, const solverConfig<T>& config, const pinObstacles& obstacles) 
    : solverBase<T>(robot, config), obstacles_(obstacles) {
  dtQP = config.dt;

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
bool safeQP<T>::initSolver() {
  // Collision model (default is false)
  if (!obstacles_.empty()) {
    isObstacle_ = true;
    
    this->data_->collision = std::make_unique<collisionModel<T>>(this->robot_);
    this->data_->collision->addObstacles(obstacles_, false, false); // no self collisions; no print
    nPair = this->data_->collision->getNumPairs();  // nPair = nLink * obstacles
    nLink = this->data_->collision->getNumLinks();
    distList_.assign(nLink, 0.);
    std::cout << "[safeQP] Num of obstalces = [" << nPair/nLink << "]" << std::endl;
  } else {
    nPair = 1;      // ≥1, to avoid memory allocation errors
  }

  // [1] Set variable size
  nX = dim_x;  nD = nPair;
  setOptSize_();
  gradMat_ = DMat<T>::Zero(nPair, dim_x);

  // [2] Create a QP solver
  // * num of variables, num of constraints, Type of Hessian matrix (HST_ZERO, HST_IDENTITY, HST_POSDEF)
  auto qp = std::make_shared<qpOASES::SQProblem>(nX, nD, qpOASES::HST_POSDEF);
  qpOASES::Options setting;
  setting.setToMPC();                   // resulting in minimum solution time
  setting.printLevel = qpOASES::PL_NONE;// NO print information
  setting.terminationTolerance = 1e-8;  // termination tolerance
  setting.epsIterRef = 1e-8;            // early termination tolerance for iterative refinement.
  qp->setOptions(setting);
  solver_ = qp;

  std::cout << "[safeQP] Formulate IK solver. dt = [" << dtQP << "]" << std::endl;
  return true;
}


/*!
 * Allocate memory
 */
template <typename T>
void safeQP<T>::setOptSize_() {
  // Eigen 
  H_ = DMat<T>::Zero(nX, nX); // RowMajor <= (default) ColMajor
  g_ = DVec<T>::Zero(nX);
  A_ = DMat<T>::Zero(nD, nX); // RowMajor <= (default) ColMajor
  lbx_ = DVec<T>::Zero(nX);
  ubx_ = DVec<T>::Zero(nX);
  lbA_ = DVec<T>::Zero(nD);
  ubA_ = DVec<T>::Zero(nD);
  // qpOASES
  H_qp_    = new T[nX * nX];  // (nx, nx) * (N+1)
  g_qp_    = new T[nX];
  A_qp_    = new T[nD * nX];  // (nd, nx) * (N+1)
  lbx_qp_  = new T[nX];
  ubx_qp_  = new T[nX];
  lbA_qp_  = new T[nD];
  ubA_qp_  = new T[nD];
  xs_qp_   = new T[nX];
}

/*!
 * Delete memory (useless, std::shared_ptr helps)
 */
template <typename T>
void safeQP<T>::deleteOpt_() {
  delete[] H_qp_;
  delete[] g_qp_;
  delete[] A_qp_;
  delete[] lbx_qp_;
  delete[] ubx_qp_;
  delete[] lbA_qp_;
  delete[] ubA_qp_;
  delete[] xs_qp_;
}


/*!
 * Cost function (EE position & EE orientation)
 *  min ||J*v - Vb||^2_Qe + ||λ*v||^2   =>
 *  min v.T * (J.T*Qe*J + λ^2) * v - 2(Vb.T*Qe*J) *v
 */
template <typename T>
void safeQP<T>::setCost_() {
  Mat6<T> Qee = Mat6<T>::Identity();  Qee.diagonal() = this->config_.Qe;

  // Hessian matrix (H)
  H_ = 2. * (J0_.transpose() * Qee * J0_ + pow(this->config_.Qs, 2) * Mat7<T>::Identity());
  
  // Gradient vector (g)
  g_ = -2. * Vb_.transpose() * Qee * J0_;
}


/*!
 * Equality constraints (position limit, safety limit)
 */
template <typename T>
void safeQP<T>::setConstraint_() {
  /* ------------------------- [lbx ≤ x ≤ ubx] ------------------------- */
  static bool firstRun = true;
  if (firstRun) {
    firstRun = false;
    lbx_= vMin;
    ubx_= vMax;
  }

  /* ------------------------- [lbA ≤ Ax ≤ ubA] ------------------------- */
  // [1] Joint position [TODO]

  // [2] Obstacle avoidance
  if (isObstacle_) {
    // Constraint matrix (A)
    A_.block( 0, 0, nPair, dim_x ) = gradMat_;

    // Compute signed distance function (SDF): obstacle 1 (1-10), obstacle 2 (11-20), ...
    // *  dmin1 ≤ d = d0 + gradient * v * Δt ≤ inf
    // *  (dmin1 - d0) / Δt ≤ gradient * v ≤ inf
    for (int i = 0; i < nPair; ++i) {
      lbA_[i] = (dMin - distList_[i]) / dtQP;
    }
  }
  // std::cout << "[safeQP] Num of lbA <= Ax <= ubA : " << lbA_.size() << std::endl;
  // 10 = 10*obs (obs = 1)
}


/*!
 * Update parameters before solving IK : EE, Collision
 * @param SE3_ref : EE configuration
 * @param q : previous joint position
 */
template <typename T>
void safeQP<T>::updateParam(const SE3& SE3_ref, const Vec7<T>& q) {
  /* ----------------------------- Initial state ----------------------------- */
  q0_ = q;
  J0_ = this->robot_.computeJacobianLocal(q);     // Jacobian in body frame

  /* ---------------------------- EE velocity ---------------------------- */
  // (SE3^-1 * SE3_ref) /dt, here is velocity, different from "robotModel::inverseKinematics()"
  SE3 SE3_0 = this->robot_.forwardKinematics(q);  // EE pose
  Vb_ = pinocchio::log6(SE3_0.actInv(SE3_ref)).toVector() / dtQP;

  /* ------------------------- Obstacle avoidance ------------------------- */
  std::vector<Vec3<T>> norms;
  std::vector<Mat67<T>> Jacobians;
  if (isObstacle_) {
    this->data_->collision->computeSDF(q, distList_, norms, Jacobians);

    // List of norm vectors (3x1), 10n pcs (std::vector <= Eigen)
    // List of Jacobian matrix (3x7), 10n pcs (std::vector <= Eigen)
    for (size_t i = 0; i < norms.size(); ++i) {
      gradMat_.row(i) = norms[i].transpose() * Jacobians[i].topRows(3);
    }
  }
}

template <typename T>
void safeQP<T>::updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) {
  updateParam(this->task_traj_[iter], q);
  (void)v;
}


/*!
 * Solve inverse kinematics (call updateParam() first)
 * @return : joint position (7x1)
 */
template <typename T>
Vec7<T> safeQP<T>::runSolver() {
  setCost_();
  setConstraint_();

  // qpOASES <= Eigen
  H_qp_ = H_.data();
  g_qp_ = g_.data();
  A_qp_ = A_.data();
  lbx_qp_ = lbx_.data();
  ubx_qp_ = ubx_.data();
  lbA_qp_ = lbA_.data();

  // Solve the QP
  Timer t1;
  int nWSR = 100;  // maximum iteration
  static bool firstRun = true;
  if (firstRun) {
    firstRun = false;
    solver_->init(H_qp_, g_qp_, A_qp_, lbx_qp_, ubx_qp_, lbA_qp_, NULL, nWSR);
  } else {
    solver_->hotstart(H_qp_, g_qp_, A_qp_, lbx_qp_, ubx_qp_, lbA_qp_, NULL, nWSR);
  }
  solver_->getPrimalSolution( xs_qp_ );
  this->data_->log.t_solve = t1.getSeconds();

  vDes_ = Vec7<T>::Map(xs_qp_, dim_x);
  qData_ = q0_;
  qDes_ = qData_ + vDes_ * dtQP;
  
  return qDes_;
}


/*!
 * Log commands and measurements in the computation
 */
template <typename T>
void safeQP<T>::updateResult(bool isLog) {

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


template class safeQP<double>;

}  // namespace qpSolver
