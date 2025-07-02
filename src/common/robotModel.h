/*! 
 * @file robotModel.h
 * @brief Manipulator model based on Pinocchio
 */

#ifndef ROBOT_MODEL_H
#define ROBOT_MODEL_H

#include "utilities/cppTypes.h"
#include "utilities/pinTypes.h"
#include "utilities/pseudoInverse.h"
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/parsers/srdf.hpp>

/*!
 * Kinematics, Dynamics, State-Space Equation.
 */
class robotModel {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  robotModel();
  ~robotModel() {}

  /* --------------------------- Kinematics --------------------------- */
  SE3 forwardKinematics(const Vec7<double>& q, const std::string& type = "");
  SE3AD forwardKinematics(const Vec7<casadi::SX>& q, const std::string& type = "");
  Vec7<double> inverseKinematics(const SE3& SE3_des, const Vec7<double>& q_pre);

  Mat67<double> computeJacobianLocal(const Vec7<double>& q, const std::string& type = "");
  Mat67<double> computeJacobianWorld(const Vec7<double>& q, const std::string& type = "");
  Mat67<double> derivativeJacobianLocal(const Vec7<double>& q, const Vec7<double>& v, const std::string& type = "");
  
  DMat<double> WeightedInverse(const DMat<double>& J, const DMat<double>& Minv, const DMat<double>& taskM);
  DMat<double> WeightedInverse(const DMat<double>& J, const DMat<double>& Minv, double threshold = 0.0001);

  // 1st-order State space equation (double or symbolic)
  Vec7<double> continuousKinematics(const Vec7<double>& u)  { return u; };
  Vec14<double> continuousKinematics(const Vec14<double>& x, const Vec7<double>& u) 
    { Vec14<double> x_next; x_next << x.tail(dof), u; return x_next; }
  casadi::SX continuousKinematics(const casadi::SX& u)  { return u; };
  casadi::SX continuousKinematics(const casadi::SX& x, const casadi::SX& u)
    { return casadi::SX::vertcat({ x(casadi::Slice(dof, 2*dof)), u }); }
  casadi::Function discreteKinematics(double dt, int order = 1);

  /* --------------------------- Dynamics --------------------------- */
  Mat7<double> inertiaMatrix(const Vec7<double>& q);
  Mat7<double> invInertiaMatrix(const Vec7<double>& q);
  DMat<double> taskInertiaMatrix(const DMat<double>& J, const Mat7<double>& Minv, double threshold = 0.0001);
  Mat7<double> coriolisMatrix(const Vec7<double>& q, const Vec7<double>& v);
  Vec7<double> gravityVector(const Vec7<double>& q);
  
  Vec7<double> inverseDynamics( const Vec7<double>& q, const Vec7<double>& v, const Vec7<double>& a, 
                                const Vec6<double>& fext = Vec6<double>::Zero());
  DVec<double> taskSpaceDynamics(const Vec7<double>& q, const Vec7<double>& v, const DVec<double>& acc, const DMat<double>& J);

  Vec7<double> addLoadTorque( const double& mass, const Vec3<double>& p, 
                              const Mat67<double>& Js, const Vec7<double>& pre_tau);

  // 2nd-order State Space Equation (double or symbolic)
  Vec14<double> continuousDynamics( const Vec14<double>& x, const Vec7<double>& u);
  // Motion (nonlinear)
  Vec14<casadi::SX> continuousDynamics( const Vec14<casadi::SX>& x, const Vec7<casadi::SX>& u);
  // Motion (linearized)
  Vec14<casadi::SX> continuousDynamics( const Vec14<casadi::SX>& x, const Vec7<casadi::SX>& u,
                                        const Vec14<casadi::SX>& x_eq, const Vec7<casadi::SX>& u_eq);
  // Motion (discrete)
  casadi::Function discreteDynamics(double dt, bool isLinearized = true, int intergator = 1);

  // 7 joints
  const int dof = 7;
  Vec7<double> max_range, min_range, velocity_limit, acceleration_limit, torque_limit;
  std::string robots_model_path, urdf_filename, srdf_filename;
  int tipJointId, tipFrameId;
  
  // double
  Model model;  Data data;

  // casadi::SX
  ADModel ad_model; ADData ad_data;

 private:
};

#endif  // ROBOT_MODEL_H
