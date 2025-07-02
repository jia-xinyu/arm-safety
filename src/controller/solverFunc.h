/*! 
 * @file solverFunc.h
 * @brief Common functions for MPC/IK solvers
 */

#ifndef SOLVER_FUNC_H
#define SOLVER_FUNC_H

#include "solverBase.h"
#include <pinocchio/autodiff/casadi.hpp>  // setCasADiSolver()

/*!
* Update initial guess over the horizon
* @param / @return : result_x = state, result_u = control
*/
template <typename T>
void shiftHorizon(std::vector<T>& result_x, T dim_x) {
  // Remove the first dim_x elements
  result_x.erase(result_x.begin(), result_x.begin() + dim_x);

  // Duplicate the last dim_x elements and Append them to the end.
  result_x.insert(result_x.end(), result_x.end()-dim_x, result_x.end());
}

template <typename T>
void shiftHorizon(std::vector<T>& result_x, 
                  std::vector<T>& result_u,  
                  T dim_x, T dim_u) {
  shiftHorizon(result_x, dim_x);
  shiftHorizon(result_u, dim_u);
}
 

/*!
* Slice reference trajectory (T = SE3, Vec7<double>, Vec14<double>, ...)
* @param / @return : whole_traj, sliced_traj = ref trajectory
*/
template <typename T>
void sliceTrajectory( size_t iter, int N, 
                      const std::vector<T>& whole_traj,
                      std::vector<T>& sliced_traj) {
  if ((iter+N) < whole_traj.size()) {
    sliced_traj.assign(whole_traj.begin() + iter, whole_traj.begin() + iter+N+1);
    
  } else {
    // Set size before reading index
    sliced_traj.resize(N+1);

    // Reach the end of reference
    for (int i = 0; i < N+1; ++i) {
      if ((iter+i) < whole_traj.size()) {
        sliced_traj[i] = whole_traj[iter+i];
      } else {
        sliced_traj[i] = whole_traj.back();
      }
    }
  }
}


/*!
* Set CasADi solvers (T = casadi::SX)
* @param x_opt : optimization variables
* @param f_obj : objective function
* @param p : parameters
* @param g : constraints
* @param type : "IPOPT" or "qpOASES"
* @param name : MPC/IK name
* @return : solver function
*/
template <typename T>
casadi::Function setCasADiSolver( const T& x_opt, const T& f_obj, 
                                  const T& p, const T& g, 
                                  const std::string& type, 
                                  const std::string& name) {
  casadi::Function solver;
  
  if (type == "IPOPT") {
    casadi::SXDict nlp_prob = { {"x", x_opt},
                                {"f", f_obj},
                                {"p", p},
                                {"g", g} };
    std::string nlp_name = "ipopt";
    casadi::Dict nlp_setting;
    nlp_setting["expand"] = true;   // replace MX with SX expressions
    nlp_setting["print_time"] = 0;  // print execution time
    nlp_setting["ipopt.max_iter"] = 100;
    nlp_setting["ipopt.print_level"] = 0;
    nlp_setting["ipopt.acceptable_tol"] = 1e-8;
    nlp_setting["ipopt.acceptable_obj_change_tol"] = 1e-6;

    solver = casadi::nlpsol("nlpsol", nlp_name, nlp_prob, nlp_setting);
    std::cout << "[" << name << "] CasADi solver = [IPOPT]" << std::endl;

  } else if (type == "qpOASES") {
    casadi::SXDict qp_prob = {{"x", x_opt},
                              {"f", f_obj},
                              {"p", p},
                              {"g", g} };
    std::string qp_name = "qpoases";
    casadi::Dict qp_setting;
    qp_setting["expand"] = true;        // replace MX with SX expressions
    qp_setting["print_time"] = 0;       // print execution time
    qp_setting["printLevel"] = "none";  // tabular/none/low/medium/high/debug_iter
    qp_setting["terminationTolerance"] = 1e-8;

    solver = casadi::qpsol("qpsol", qp_name, qp_prob, qp_setting);
    std::cout << "[" << name << "] CasADi solver = [qpOASES]" << std::endl;

  } else {
    throw std::runtime_error("[Solver] [ERROR] Unsupported CasADi solver.");
  }

  return solver;
}


/*!
* Compute the replusive force
* @param distList, norms, Jacobians : computeSDF()
* @param Jb, v : measurements
* @param dMin1, dMin2 : distance thresholds
* @param isReplusive : if replusive motion
* @return : repData struct
*/
template <typename T>
void computeRepForce( const std::vector<T>& distList, 
                      const std::vector<Vec3<T>>& norms,
                      const std::vector<Mat67<T>>& Jacobians, 
                      const Mat67<T>& Jb, const Vec7<T>& v,
                      T dMin1, T dMin2, int nLink, bool isReplusive, 
                      repForceData<T>& repData) {
  // [1] Find the min distance
  auto it = std::min_element(distList.begin(), distList.end());
  repData.idx = std::distance(distList.begin(), it);
  repData.distMin = *it;              // distMin = distList[idx];
  
  int& idx = repData.idx;
  T& distMin = repData.distMin;
  T& relaxCoeff = repData.relaxCoeff;
  const T& Kshape = repData.Kshape;  const T& Kstiff = repData.Kstiff;

  // [2] Reset data
  repData.reset();                    // coeff = 1
  if (distMin < 1e-8)  distMin = 0.;  // positive value (≥ 0)
  int Lidx = idx % nLink;             // select the link involved

  if (isReplusive) {
    if (distMin > dMin2 - 1e-8) {     // d ≥ d2, coeff = 1
      // std::cout << "[RepForce] too far, NO replusion, distance = " << distMin << std::endl;
    } else {
      // vector 1 (vel): robot velocity at point A = JiA * dq
      // vector 2 (vRep): obstacle -> robot
      DMat<T> JacobianMin = Jacobians[idx].topRows(3);  Vec3<T> normMin(norms[idx]);
      Vec3<T> vel = JacobianMin * v;  vel.normalize();  Vec3<T>& vRep = normMin;

      // [3] Goal relaxation term λ
      if (!repData.isFullPose) {
        T unit = (dMin2 - distMin) / (dMin2 - dMin1);   // unit = (d2->d1, 0->1)
        relaxCoeff = std::exp(- abs(Kshape) * unit);    // d < d2, coeff = (1->0) => relax more
      }
      std::cout << "[RepForce] link (1-10) = " << Lidx+1 << "], "
                << "distance = [" << distMin << "], "
                << "vel.dot(vRep) = [" << vel.dot(vRep) << "], "
                << "relaxCoeff = [" << relaxCoeff << "]" << std::endl;
    
      // [4] Null space (7x7)
      DMat<T> Jt = (repData.isFullPose) ? Jb : Jb.topRows(3); // pos + ori, pos (default)
      Mat7<T> Nt = Mat7<T>::Identity() - pseudoInverse<T>(Jt) * Jt;

      // Nt * pinv(Ji) * norm * k (7x1)
      repData.dampVec = Nt * pseudoInverse<T>(JacobianMin) * normMin * Kstiff;
      // norm.T * Ji (7x1)
      repData.gradMin = normMin.transpose() * JacobianMin;
      // norm * K * Δd (3x1)
      repData.vRep = normMin * Kstiff * (dMin2 - distMin);    // log for plot
    }
  }
}

#endif  // SOLVER_FUNC_H
