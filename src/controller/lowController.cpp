/*! 
 * @file lowController.cpp
 * @brief Low-level controllers for trajectory tracking
 */

#include "lowController.h"
#include "basicControl.h"   // PID, SMC, ...
#include "utilities/utilities_print.h"

/*!
 * PD feedback control
 * @return : joint torque (7x1)
 */
template <typename T>
Vec7<T> lowController<T>::PD() {
  Vec7<T> q_err = cmd.q - data.q;
  Vec7<T> v_err = cmd.v - data.v;
  return pdCtrl<T>(KpJoint_, q_err, KdJoint_, v_err);
}


/*!
 * [Motion] Computed torque control
 * @return : joint torque (7x1)
 */
template <typename T>
Vec7<T> lowController<T>::computedTorque(const Vec6<T>& wrench) {
  Vec7<T> q_err = cmd.q - data.q;
  Vec7<T> v_err = cmd.v - data.v;

  // Commanded acceleration (7x1), a_des = 0
  Vec7<T> a_cmd = Vec7<T>::Zero() + pdCtrl<T>(KpAcc_, q_err, KdAcc_, v_err);

  // Note to remove gravity before sending to motors
  return robot_.inverseDynamics(data.q, data.v, a_cmd, wrench);
}

template <typename T>
Vec7<T> lowController<T>::computedTorquePD(const Vec6<T>& wrench) {
  
  // Note to remove gravity before sending to motors
  return computedTorque(wrench) + PD();
}


/* --------------------------- Contact-safe modules --------------------------- */

/*!
 * [Proposed] Hierarchical safe control
 */
template <typename T>
void lowController<T>::commonPortion() {
  // Task Jacobian (6x7)
  Jt_ = robot_.computeJacobianLocal(data.q);  // local frame

  // End-effector pose
  SE3 SE3_des = robot_.forwardKinematics( cmd.q );
  SE3 SE3_data = robot_.forwardKinematics( data.q );
  Vec6<T> V_des = robot_.computeJacobianLocal( cmd.q ) * cmd.v;
  Vec6<T> V_data = robot_.computeJacobianLocal( data.q ) * data.v; 

  // In [actual] body frame
  SE3 SE3_diff = SE3_data.actInv(SE3_des);    // (SE3_data)^-1 * SE3_des

  Vec6<T> X_err = pinocchio::log6(SE3_diff).toVector();  
  Vec6<T> V_err = SE3_diff.toActionMatrix() * V_des - V_data;  

  // [Priority 1] acceleration in tasks space (6x1), xdd_des = 0
  Vec6<T> xdd_cmd = Vec6<T>::Zero() + pdCtrl<T>(Ktask_, X_err, Dtask_, V_err);

  // EE wrench (6x1) in local frame
  wrench_ = robot_.taskSpaceDynamics(data.q, data.v, xdd_cmd, Jt_);

  // [Priority 2] joint-space tracking
  Vec7<T> q_err = cmd.q - data.q;
  Vec7<T> v_err = cmd.v - data.v;
  tau_joint_ = pdCtrl<T>(KpJoint_, q_err, KdJoint_, v_err);

  // Inverse of Jacobian (7x6)
  Jinv_ = pseudoInverse<T>(Jt_);
  // Minv_ = robot_.invInertiaMatrix(data.q);
  // Jinv_ = robot_.WeightedInverse(Jt_, Minv);
  
  // Null space (7x7)
  Nt_ = Mat7<T>::Identity() - Jinv_ * Jt_;  // position + orientation
}


/*!
 * [Novelty] Safe contact control
 * @param index : index of the collied link
 * @param tau_ext : external torque
 * @param f_des : max contact force
 * @return : joint torque (7x1)
 */
template <typename T>
Vec7<T> lowController<T>::safeContact(int index, const Vec7<T>& tau_ext, T f_des) {
  // Jt.T * wrench + Nt.T * tau_contact

  // [1] Wrench that is compensated external torque (6x1)
  Vec6<T> wrench_no_ext = wrench_ - Jinv_.transpose() * tau_ext;


  // [2] Contact reaction
  DMat<T> Ji = DMat<T>::Zero(3, 7);
  Vec3<T> force_ext = Vec3<T>::Zero();  Vec3<T> unit = Vec3<T>::Zero();
  if (index > -1) {
    // Contact Jacobian (3x7)
    Ji.block(0,0,3,index+1) = Jt_.block(0,0,3,index+1);   // local frame

    // Contact force (3x1), same as in "externalTorque.cpp"
    force_ext = pseudoInverse<T>(Ji).transpose() * tau_ext;

    // Contact direction (3x1)
    if (force_ext.norm() > 1e-5)  unit = force_ext / force_ext.norm();
  }
  // Desired contact force (3x1) => contact torque
  Vec7<T> tau_contact = Ji.transpose() * (unit * f_des);  // (ui^T * Ji)^T * f_des

  #if 0
  pretty_print(force_ext, std::cout, "Estimated contact force (N)");
  std::cout << "[lowController] Norm of contact force = [" << force_ext.norm()  
            << "] is limited to = [" << f_des << "] (N)" << std::endl;
  #endif

  // Null space, not affect EE position (7x7)
  DMat<T> Jpos = Jt_.topRows(3);
  Nt_ = Mat7<T>::Identity() - pseudoInverse<T>(Jpos) * Jpos;  // position


  // [3] Reduced null space
  DMat<T> tmp = unit.transpose() * Ji * Nt_;    // (ui^T * Ji) * Nt
  DMat<T> Nc = Nt_ * (Mat7<T>::Identity() - pseudoInverse<T>(tmp) * tmp);


  // [4] Check if leave the contact => zero force
  Vec7<T> tau_free = computedTorquePD();        // free tracking
  T direction = tau_free.dot(tau_ext);

  Vec7<T> tau_final;
  if (direction > 0) {
    tau_final = robot_.inverseDynamics(data.q, data.v, Vec7<T>::Zero());
    std::cout << "[lowController] Leave the contact. Direction = " << direction << std::endl;
  } else {
    tau_final = Jt_.transpose() * wrench_no_ext + Nt_.transpose() * tau_contact;
  }

  return tau_final;
}


template class lowController<double>;
