/*! 
 * @file robotModel.cpp
 * @brief Manipulator model based on Pinocchio
 */

#include "robotModel.h"
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/aba-derivatives.hpp>

// THIS_PROJECT is defined by the CMakeLists.txt, while you can also define the path here.
#ifndef THIS_PROJECT
  #define THIS_PROJECT "../.."
#endif

/*!
 * Constructor
 */
robotModel::robotModel() {
  robots_model_path = THIS_PROJECT + std::string("/robot");

  // Load URDF & Create model
  urdf_filename = robots_model_path + std::string("/panda_arm_hand.urdf");
  srdf_filename = robots_model_path + std::string("/panda_arm_hand.srdf");
  Model model_full;  pinocchio::urdf::buildModel(urdf_filename, model_full);

  // Build a reduced robot model given a list of joints to lock
  std::vector<pinocchio::JointIndex> locked_joints;
  locked_joints.push_back( model_full.getJointId("panda_finger_joint1") );   // 8
  locked_joints.push_back( model_full.getJointId("panda_finger_joint2") );   // 9
  pinocchio::buildReducedModel(model_full, locked_joints, DVec<double>::Zero(model_full.nq), model);

  // Add the end-effector frame
  // - parent joint is 7
  // - previous frame is 26 (panda_rightfinger)
  // - operational frame: user-defined frames that are defined at runtime
  SE3 framePlacement(Mat3<double>::Identity(), Vec3<double>::Zero());
  framePlacement.translation()[2] = 0.1070+0.1034;  // joint7-hand, hand-tip
  const int preFrameID = 26;
  model.addFrame(pinocchio::Frame ("tip", 7, preFrameID, framePlacement, pinocchio::OP_FRAME));  
  
  tipJointId = model.getJointId("panda_joint7");  // 7
  tipFrameId = model.getFrameId("tip");           // 27

  // Create data
  Data data_temp(model);
  data = data_temp;

  // Build symbolic expression
  ad_model = model.cast<casadi::SX>();
  ADData ad_data_temp(ad_model);
  ad_data = ad_data_temp;

  std::cout << "[Robot] Loaded urdf model: " << model.name << std::endl;
 
  /* ------ https://frankaemika.github.io/docs/control_parameters.html ------ */
  // Joint position limit (unit: rad)
  max_range << 2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973;
  min_range << -2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973;
  
  // Joint velocity limit (unit: rad/s) 
  velocity_limit << 2.1750, 2.1750, 2.1750, 2.1750, 2.6100, 2.6100, 2.6100;

  // Joint acceleration limit (unit: rad/s^2) 
  acceleration_limit << 15., 7.5, 10., 12.5, 15., 20., 20.;

  // Joint torque limit (unit: N.m) 
  torque_limit << 87., 87., 87., 87., 12., 12., 12.;
}


/* --------------------------- Kinematics --------------------------- */

/*!
 * Forward kinematics
 * @param q : joint position (7x1)
 * @param type : "frame" (default) or "joint"
 * @return : end-effector pose
 */
SE3 robotModel::forwardKinematics(const Vec7<double>& q, const std::string& type) {
  // double
  pinocchio::forwardKinematics(model, data, q);
  if (type == "joint") {
    return data.oMi[tipJointId];                    // joint placements
  } else {
    pinocchio::updateFramePlacements(model, data);  // frame placements
    return data.oMf[tipFrameId];
  }
}
SE3AD robotModel::forwardKinematics(const Vec7<casadi::SX>& q, const std::string& type) {
  // double
  pinocchio::forwardKinematics(ad_model, ad_data, q);
  if (type == "joint") {
    return ad_data.oMi[tipJointId];                       // joint placements
  } else {
    pinocchio::updateFramePlacements(ad_model, ad_data);  // frame placements
    return ad_data.oMf[tipFrameId];
  }
}


/*!
 * Inverse kinematics by numerical method without constraints
 * @param SE3_des : end-effector configuration
 * @param q_pre : last joint position (as close to the target angle as possible)
 * @return : desired joint position (-2pi,+2pi)
 */
Vec7<double> robotModel::inverseKinematics(const SE3& SE3_des, const Vec7<double>& q_pre) {
  Vec7<double> q(q_pre);
  SE3 SE3_data;
  DMat<double> Jb, Jb_pinv;
  Vec6<double> Vb;

  // error (SI unit)
  int i = 0;
  double error = 1e-4;
  int maxiterations = 20;
  bool success = false;
  while (i < maxiterations) {
    // Pose error (SE3)
    SE3_data = forwardKinematics(q);
    SE3 SE3_diff = SE3_data.actInv(SE3_des);    // (SE3_data)^-1 * SE3_des

    // Pose error (6x1 vector)
    Vb = pinocchio::log6(SE3_diff).toVector();  // in [actual] body frame    
    if(Vb.norm() < error) {
      success = true;
      break;
    }

    // Body Jacobian
    Jb = computeJacobianLocal(q); // body frame
    q += pseudoInverse<double>(Jb) * Vb;  // Jb.inverse() can't work
    i += 1;
  }

  if (!success) {
    std::cout << "[Robot] [Warning] difficult to find IK solution !"<< std::endl;
  }
  return q;
}


/*!
 * Compute Jacobian matrix in [local] frame
 * @param q : joint position (7x1)
 * @param type : "frame" (default) or "joint"
 * @return : Jacobian matrix (6x7)
 */
Mat67<double> robotModel::computeJacobianLocal(const Vec7<double>& q, const std::string& type) {
  // Fill J with zero elements (!!!)
  DMat<double> jacobian(6, model.nv);
  jacobian.setZero();

  // In local frame
  if (type == "joint") {
    pinocchio::computeJointJacobian(model, data, q, tipJointId, jacobian);
  } else {
    pinocchio::computeFrameJacobian(model, data, q, tipFrameId, jacobian);
  }

  return jacobian;
}


/*!
 * Compute Jacobian matrices in [world] frame
 * @param q : joint position (7x1)
 * @param type : "frame" (default) or "joint"
 * @return : Jacobian matrix (6x7)
 */
Mat67<double> robotModel::computeJacobianWorld(const Vec7<double>& q, const std::string& type) {
  // Fill J with zero elements (!!!)
  DMat<double> jacobian(6, model.nv);
  jacobian.setZero();

  // In world frame
  if (type == "joint") {
    Mat67<double> Jb = computeJacobianLocal(q, "joint");
    SE3 eeSE3 = forwardKinematics(q, "joint");
    SE3::ActionMatrixType sXb = eeSE3.toActionMatrix(); // Adjoint map
    
    // Convert local frame to world frame, Js = Ad(Tsb) * Jb 
    return sXb * Jb;
  } else {
    pinocchio::computeFrameJacobian(model, data, q, tipFrameId, pinocchio::ReferenceFrame::WORLD, jacobian);
  }

  return jacobian;
}


/*!
 * Compute time derivative of Jacobian matrix in [local] frame
 * @param q : joint position (7x1)
 * @param type : "frame" (default) or "joint"
 * @return : derivative of Jacobian matrix (6x7)
 */
Mat67<double> robotModel::derivativeJacobianLocal(const Vec7<double>& q, 
                                                  const Vec7<double>& v, 
                                                  const std::string& type) {
  // Compute all dJ
  pinocchio::computeJointJacobiansTimeVariation(model, data, q, v);

  // Fill dJ with zero elements (!!!)
  DMat<double> dJ(6, model.nv);
  dJ.setZero();

  // Time derivative of Jacobian
  if (type == "joint") {
    pinocchio::getJointJacobianTimeVariation(model, data, tipJointId, 
                                pinocchio::ReferenceFrame::LOCAL, dJ);
  } else {
    pinocchio::getFrameJacobianTimeVariation(model, data, tipFrameId, 
                                pinocchio::ReferenceFrame::LOCAL, dJ);
  }

  return dJ;
}


/*!
 * [Pseudo inverse] dynamically consistent inverse (inertia-weighted)
 * @param J : Jacobian matrix
 * @param Minv : inverse of inertia matrix
 * @param taskM : task inertia matrix
 * @return : Jinv = M^-1 * J^T * A
 */
DMat<double> robotModel::WeightedInverse( const DMat<double>& J, 
                                          const DMat<double>& Minv, 
                                          const DMat<double>& taskM) {
  return Minv * J.transpose() * taskM;
}
DMat<double> robotModel::WeightedInverse( const DMat<double>& J,
                                          const DMat<double>& Minv, 
                                          double threshold) {
  // Task inertia matrix (6x6, 3x3, ...)
  DMat<double> taskM = taskInertiaMatrix(J, Minv, threshold);
  
  return WeightedInverse(J, Minv, taskM);
}
// [Pseudo inverse] SVD-based, see "utilities/pseudoInverse.h"


/*!
 * [Symbolic expression] discrete state space equation (1st / 2nd order)
 * @param dt : time step; 
 * @param order : 1 (default) or 2
 * @return : CasADi function
 */
casadi::Function robotModel::discreteKinematics(double dt, int order) { 
  typedef casadi::SX caSX;

  int num = 1;
  if (order == 2) num = 2;
  
  // CasADi variables
  caSX x_ca = caSX::sym("x", num*dof);
  caSX x_next_ca = caSX::sym("x_next", num*dof);
  caSX u_ca = caSX::sym("u", dof);

  // 1st: q_next = q + v*dt
  // 2nd: q_next = q + v*dt; v_next = v + a*dt
  if (order == 2) {
    x_next_ca = x_ca + dt * continuousKinematics(x_ca, u_ca); 
  } else {
    x_next_ca = x_ca + dt * continuousKinematics(u_ca); 
  }

  return casadi::Function("discreteDynamics", {x_ca, u_ca}, {x_next_ca});
}


/* --------------------------- Dynamics --------------------------- */

/*!
 * Inertia matrix
 * @param q : joint position (7x1)
 * @return : inertia matrix (7x7)
 */
Mat7<double> robotModel::inertiaMatrix(const Vec7<double>& q) {
  pinocchio::crba(model, data, q);
  return data.M;
}

/*!
 * Inverse of inertia matrix
 * @param q : joint position (7x1)
 * @return : inverse of inertia matrix (7x7)
 */
Mat7<double> robotModel::invInertiaMatrix(const Vec7<double>& q) {
  pinocchio::computeMinverse(model, data, q);
  return data.Minv;
}


/*!
 * Task inertia matrix (6x6, 3x3, ...)
 * @param J : Jacobian matrix
 * @param Minv : inverse of inertia matrix
 * @param threshold : 0.0001 (default)
 * @return : A = (J * M^-1 *J^T)^-1
 */
DMat<double> robotModel::taskInertiaMatrix( const DMat<double>& J, 
                                            const Mat7<double>& Minv, 
                                            double threshold) {
  return pseudoInverse<double>(J * Minv * J.transpose(), threshold);
}


/*!
 * Coriolis-centrifugal matrix
 * @param q : joint position (7x1)
 * @param v : joint Velocity (7x1)
 * @return : C = Coriolis-centrifugal matrix (7x7)
 */
Mat7<double> robotModel::coriolisMatrix(const Vec7<double>& q, const Vec7<double>& v) {
  pinocchio::computeCoriolisMatrix(model, data, q, v);
  return data.C;
}

/*!
 * Gravity vector
 * @param q : joint position (7x1)
 * @return : g = gravity vector (7x1)
 */
Vec7<double> robotModel::gravityVector(const Vec7<double>& q) {
  pinocchio::computeGeneralizedGravity(model, data, q);
  return data.g;
}


/*!
 * Inverse dynamics (RNEA, Recursive Newton-Euler algorithm)
 * @param q, v, a : robot states (7x1), 
 * @param F : external wrench on the EE (6x1, optional)
 * @return : joint torque (7x1)
 */
Vec7<double> robotModel::inverseDynamics( const Vec7<double>& q, 
                                          const Vec7<double>& v,
                                          const Vec7<double>& a,
                                          const Vec6<double>& F) {
  // Joint torque
  if (F.isZero(1e-9)) {
    pinocchio::rnea(model, data, q, v, a);
  } else {
    PINOCCHIO_ALIGNED_STD_VECTOR(pinocchio::Force) fext(model.joints.size(), pinocchio::Force::Zero());
    fext[tipJointId] = F;
    pinocchio::rnea(model, data, q, v, a, fext);
  }

  return data.tau;
}


/*!
 * Task-space dynamics
 * @param q, v : joint states (7x1)
 * @param acc : EE states (6x1)
 * @param Jb : Jacobian in task space (6x7)
 * @return : wrench (6x1)
 */
DVec<double> robotModel::taskSpaceDynamics( const Vec7<double>& q, 
                                            const Vec7<double>& v,
                                            const DVec<double>& acc,
                                            const DMat<double>& Jb) {
  // Robot states
  Vec7<double> a = Vec7<double>::Zero();

  // Coriolis + gravity
  pinocchio::rnea(model, data, q, v, a);
  Vec7<double> hVector = data.tau;

  // Task inertia matrix (6x6)
  Mat7<double> Minv = invInertiaMatrix(q);
  DMat<double> taskM = taskInertiaMatrix(Jb, Minv);

  // Kin-inv or Dyn-inv (7x6) => same
  DMat<double> Jinv = pseudoInverse<double>(Jb);
  // DMat<double> Jinv = WeightedInverse(Jb, Minv, taskM);

  #if 0
  // If considering derivate of J (6x7) => no need
  Mat67<double> dJ = derivativeJacobianLocal(q, v);
  DVec<double> wrench = taskM * acc + Jinv.transpose() * hVector - taskM * dJ * v;
  
  #else
  // Removing dJ seems right
  DVec<double> wrench = taskM * acc + Jinv.transpose() * hVector;
  #endif

  // (6x1) vector
  return wrench;
}


/*!
 * Compute torque after adding load on the End-Effector
 * Assuming CoM of load is exactly at the origin of end-effector
 * @param mass : payload (kg)
 * @param p : CoM position in [world]frame (3x1)
 * @param Js : Jacobian in [world] frame (6x7)
 * @param pre_tau : joint torque without payload
 * @return : final torque
 */
Vec7<double> robotModel::addLoadTorque( const double& mass, 
                                        const Vec3<double>& p,
                                        const Mat67<double>& Js, 
                                        const Vec7<double>& pre_tau) {
  // Gravity
  Vec3<double> _gravity;
  _gravity << 0, 0, -9.81;
  Vec3<double> G = _gravity * mass;

  // Wrench in world frame
  Vec6<double> GWrench;
  GWrench.head(3) = pinocchio::skew(p) * G;
  GWrench.tail(3) = G;

  Vec7<double> post_tau = pre_tau - Js.transpose() * GWrench;

  return post_tau;
}


/*!
 * Forward Dynamics (ABA, Articulated-Body algorithm)
 * @param x : state (q,v, 14x1)
 * @param u : control (7x1)
 * @return : x_dot = derivative of state (v,a, 14x1)
 */
Vec14<double> robotModel::continuousDynamics( const Vec14<double>& x, 
                                              const Vec7<double>& u) {
  // double
  Vec7<double> q(x.head(dof)), v(x.tail(dof)), tau(u);  // pos, vel, tau

  // Compute acceleration
  pinocchio::aba(model, data, q, v, tau);

  // Derivative of state (14x1)
  Vec14<double> x_dot;
  x_dot << x.tail(dof), data.ddq.head(dof);

  return x_dot;
}

/*!
 * [Symbolic expression] Forward dynamics (FAIL in OP due to nonlinearity)
 * @param x : state (q,v, 14x1)
 * @param u : control (7x1)
 * @return : x_dot = derivative of state (v,a, 14x1)
 */
Vec14<casadi::SX> robotModel::continuousDynamics( const Vec14<casadi::SX>& x, 
                                                  const Vec7<casadi::SX>& u) {
  // Symbolic
  Vec7<casadi::SX> q(x.head(dof)), v(x.tail(dof)), tau(u); // pos, vel, tau

  // Compute acceleration
  pinocchio::aba(ad_model, ad_data, q, v, tau);

  // Derivative of state (14x1)
  Vec14<casadi::SX> x_dot;
  x_dot << x.tail(dof), ad_data.ddq.head(dof);

  return x_dot;
}


/*!
 * [Symbolic expression] Forward dynamics (Linearization)
 * @param x : state (q,v, 14x1)
 * @param u : control (7x1)
 * @param x_eq, u_eq : equilibrium point
 * @return : x_dot = derivative of state (v,a, 14x1)
 */
Vec14<casadi::SX> robotModel::continuousDynamics( const Vec14<casadi::SX>& x, 
                                                  const Vec7<casadi::SX>& u,
                                                  const Vec14<casadi::SX>& x_eq,
                                                  const Vec7<casadi::SX>& u_eq) {
  // Symbolic
  Vec7<casadi::SX> q(x.head(dof)), v(x.tail(dof)), a, tau(u);   // pos, vel, acc, tau
  Vec7<casadi::SX> q_eq(x_eq.head(dof)), v_eq(x_eq.tail(dof)), tau_eq(u_eq);  // equilibrium point

  // Linearized model
  pinocchio::computeABADerivatives(ad_model, ad_data, q_eq, v_eq, tau_eq);

  // Fill Minv
  ad_data.Minv.triangularView<Eigen::StrictlyLower>() 
    = ad_data.Minv.transpose().triangularView<Eigen::StrictlyLower>();

  a = ad_data.ddq + ad_data.ddq_dq * (q - q_eq) 
    + ad_data.ddq_dv * (v - v_eq) + ad_data.Minv * (tau - tau_eq);

  // Derivative of state (14x1)
  Vec14<casadi::SX> x_dot;
  x_dot << x.tail(dof), a.head(dof);

  return x_dot;
}


/*!
 * [Symbolic expression] discrete state space equation (2nd order)
 * @param dt : time step
 * @param isLinearized : true (default)
 * @param intergator : Euler (default) / RK4 
 * @return : CasADi function
 */
casadi::Function robotModel::discreteDynamics(double dt, bool isLinearized, int intergator) {
  typedef casadi::SX caSX;
  
  // CasADi variables
  caSX x_ca = caSX::sym("x", 2*dof);
  caSX u_ca = caSX::sym("u", dof);
  Vec14<caSX> x;
  Vec7<caSX> u;       // Pinocchio <= CasADi
  x = Vec14<caSX>::Map( static_cast<std::vector<caSX>>(x_ca).data(), 2*dof );
  u = Vec7<caSX>::Map( static_cast<std::vector<caSX>>(u_ca).data(), dof );
  
  // Equilibrium point
  caSX x_eq_ca = caSX::sym("x_eq", 2*dof);
  caSX u_eq_ca = caSX::sym("u_eq", dof);
  Vec14<caSX> x_eq;
  Vec7<caSX> u_eq;   // Pinocchio <= CasADi
  x_eq = Vec14<caSX>::Map( static_cast<std::vector<caSX>>(x_eq_ca).data(), 2*dof );
  u_eq = Vec7<caSX>::Map( static_cast<std::vector<caSX>>(u_eq_ca).data(), dof );

  // Intergator (Euler / RK4)
  Vec14<caSX> x_dot, k1, k2, k3, k4;
  caSX x_dot_ca(2*dof, 1), k1_ca(2*dof,1), k2_ca(2*dof,1), k3_ca(2*dof,1), k4_ca(2*dof,1);
  
  caSX x_next_ca = caSX::sym("x_next", 2*dof);
  switch (intergator) {
    case 1:
      // Derivative of state (14x1)
      if (isLinearized) {
        x_dot = continuousDynamics(x, u, x_eq, u_eq);
      } else {
        x_dot = continuousDynamics(x, u);
      }

      // CasADi <= Pinocchio
      for(int i = 0; i < 2*dof; ++i) {
        x_dot_ca(i) = x_dot[i];
      }
      x_next_ca = x_ca + dt * x_dot_ca;
      break;

    case 2:
      // Derivative of state (14x1)
      if (isLinearized) {
        k1 = continuousDynamics(x,            u,  x_eq, u_eq);
        k2 = continuousDynamics(x+0.5*dt*k1,  u,  x_eq, u_eq);
        k3 = continuousDynamics(x+0.5*dt*k2,  u,  x_eq, u_eq);
        k4 = continuousDynamics(x+dt*k3,      u,  x_eq, u_eq);
      } else {
        k1 = continuousDynamics(x,            u);
        k2 = continuousDynamics(x+0.5*dt*k1,  u);
        k3 = continuousDynamics(x+0.5*dt*k2,  u);
        k4 = continuousDynamics(x+dt*k3,      u);
      }

      // CasADi <= Pinocchio
      for(int i = 0; i < 2*dof; ++i) {
        k1_ca(i) = k1[i];
        k2_ca(i) = k2[i];
        k3_ca(i) = k3[i];
        k4_ca(i) = k4[i];
      }
      x_next_ca = x_ca + dt * (k1_ca + 2 * (k2_ca + k3_ca) + k4_ca) / 6.0;
      break;

    default:
      throw std::runtime_error("[Robot] [ERROR] Unsupported intergator. Should be 1 or 2.");
  }

  casadi::Function func;
  if (isLinearized) {
    func = casadi::Function("discreteDynamics", {x_ca, u_ca, x_eq_ca, u_eq_ca}, {x_next_ca});
  } else {
    func = casadi::Function("discreteDynamics", {x_ca, u_ca}, {x_next_ca});
  }

  return func;
}
