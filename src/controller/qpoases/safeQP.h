/*! 
 * @file safeQP.h
 * @brief Collision-free inverse kinematics (IK) solver
 */

#ifndef SAFE_QP_H
#define SAFE_QP_H

#include <qpOASES.hpp>
#include "solverFunc.h"

namespace qpSolver {

template <typename T>
class safeQP : public solverBase<T> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  safeQP(robotModel& robot, const solverConfig<T>& config, const pinObstacles& obstacles);
  ~safeQP() {}

  bool initSolver() override;
  void updateParam(const SE3& SE3_ref, const Vec7<T>& q);
  void updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) override;
  Vec7<T> runSolver() override;
  void updateResult(bool isLog = false) override;
  
 private:
  void setOptSize_();
  void deleteOpt_();
  void setCost_();
  void setConstraint_();

  // Constants
  T dtQP;  int dim_x;
  Vec7<T> qMax, qMin, vMax, vMin;
  T dMin;  int nPair, nLink;
  int nX, nD;   // num of variables, constraints

  // Obstacle avoidance
  pinObstacles obstacles_;
  bool isObstacle_ = false;

  /* ------------------------- qpOASES ------------------------- */
  std::shared_ptr<qpOASES::SQProblem> solver_;
  T* H_qp_;
  T* g_qp_;
  T* A_qp_;
  T* lbx_qp_;
  T* ubx_qp_;
  T* lbA_qp_;
  T* ubA_qp_;
  T* xs_qp_;

  // RowMajor <= (default) ColMajor
  Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> H_;
  Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> A_;
  DVec<T> g_, lbx_, ubx_, lbA_, ubA_;

  /* --------------------------- IK --------------------------- */
  Vec7<T> q0_; Mat67<T> J0_; Vec6<T> Vb_;

  std::vector<T> distList_;  DMat<T> gradMat_;  // avoidance
  Vec7<T> qData_, qDes_, vDes_;
};

}  // namespace qpSolver

#endif  // SAFE_QP_H
