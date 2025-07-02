/*! 
 * @file lowController.h
 * @brief Low-level controllers for trajectory tracking
 */

#ifndef LOW_CONTROLLER_H
#define LOW_CONTROLLER_H

#include "robotModel.h"
#include "robotParameter.h"

/*!
 * Low-level controllers
 */
template <typename T>
class lowController {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  lowController(robotModel& robot) : robot_(robot) {}
  ~lowController() {}
  
  void setJointGain(const Vec7<T>& KpJoint, const Vec7<T>& KdJoint) 
    { KpJoint_ = KpJoint; KdJoint_ = KdJoint; }
  void setJointAcc(const Vec7<T>& KpAcc, const Vec7<T>& KdAcc) 
    { KpAcc_ = KpAcc; KdAcc_ = KdAcc; }
  void setTaskAcc(const Vec6<T>& Ktask, const Vec6<T>& Dtask)
    { Ktask_ = Ktask; Dtask_ = Dtask; }

  Vec7<T> PD();
  Vec7<T> computedTorque( const Vec6<T>& wrench = Vec6<T>::Zero() );  
  Vec7<T> computedTorquePD( const Vec6<T>& wrench = Vec6<T>::Zero() );  

  void commonPortion();
  Vec7<T> safeContact(int index, const Vec7<T>& tau_ext, T f_des);

  jointParam<T> cmd;
  jointParam<T> data;

 private:
  robotModel robot_;
  T dt_;

  Vec7<T> KpJoint_, KdJoint_, KpAcc_, KdAcc_;
  Vec6<T> Ktask_, Dtask_;
  DMat<T> Jt_, Jinv_, Nt_, Minv_;
  Vec7<T> tau_joint_;
  Vec6<T> wrench_;
};

#endif  // LOW_CONTROLLER_H
