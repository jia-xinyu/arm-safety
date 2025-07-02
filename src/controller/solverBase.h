/*! 
 * @file solverBase.h
 * @brief Abstract class for MPC/IK solvers
 */

#ifndef SOLVER_BASE_H
#define SOLVER_BASE_H

#include "robotParameter.h"
#include "collisionModel.h"

#include "utilities/Timer.h"
#include "utilities/utilities_print.h"

/*!
* Data of the replusive force
*/
template <typename T>
struct repForceData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  void reset() {
    relaxCoeff = 1.;
    vRep.setZero();
    dampVec.setZero();
    gradMin.setZero();
  }
  T Kshape = 0.;         // shaping factor for exponential curve (alpha)
  T Kstiff = 0.;         // replusive gain
  int isFullPose = 0;    // task types: full pose (pos + ori), or only pos (default = 0)
  
  int idx = -1;                       // index of the closest collision pair
  T distMin = 0.;                     // min distance
  T relaxCoeff = 1.;                  // goal relaxation coefficient (default = 1)
  Vec3<T> vRep = Vec3<T>::Zero();     // replusive vector (for RViz)
  Vec7<T> dampVec = Vec7<T>::Zero();  // intermediate variable
  Vec7<T> gradMin = Vec7<T>::Zero();  // gradient of the distMin
};


/*!
* Log for plotting
*/
template <typename T>
struct logData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  T t_solve = 0.;             // solution time
  std::vector<T> distances;   // distances of all collision pairs
  repForceData<T> rep;        // data of replusive force

  // ADMM data
  int admm_iter = 0;          // ADMM iteration
  T admm_res_primal = 0.;     // primal residual
  T admm_res_dual = 0.;       // dual residual
};


/*!
 * Configuration of MPC/IK sovlers
 */
template <typename T>
struct solverConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  T dt;               // time step (s)
  int N;              // horizon

  // Common
  Vec6<T> Qe, Qef;    // EE pose weights
  T Q, Qs, R, Qf, Qsf;// joint weights: pos (Q), vel (Qs), input (R)

  // ADMM
  T sigma;            // scalar penalty σ for consistency constraints
  T th_primal;        // threshold for the primal residual
  T th_dual;          // threshold for the dual residual
  int max_iter;       // maximum iteration of ADMM loop
  int ifPrint;        // print residuals

  // FDDP
  T weight_limit;     // weight of joint limits
  T weight_obstacle;  // weight of obstacle avoidance

  // safeTaskMPC
  T Kshape;           // shaping factor for exponential curve (alpha)
  T Kstiff;           // replusive gain
  int isFullPose;     // task types: full pose (pos + ori), or only pos (default = 0)
};


/*!
* Results of MPC/IK sovlers
*/
template <typename T>
struct solverData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  // Update position of dynamic obstacles
  void updateGeometry(const std::vector<envGeometry<T>>& geometries) {
    for (size_t i = 0; i < geometries.size(); ++i){
      if (geometries[i].if_dyn) {
        const size_t id = collision->geom_model.getGeometryId( geometries[i].name );
        collision->geom_model.geometryObjects[id].placement.translation() = geometries[i].oxyz;
      }
    }
  }

  jointParam<T> cmd;              // joint command (control input)
  jointParam<T> data;             // joint measurement (current state)

  std::vector<Vec7<T>> predict;   // joint state precidtion
  std::shared_ptr<collisionModel<T>> collision;
  logData<T> log;                 // log data (optional)

  bool isObstacle = false;        // flag of obstacle avoidance
  bool isReplusive = false;       // flag of task-oriented avoidance
};


/*!
 * Abstract class for MPC/IK sovlers
 */
template <typename T>
class solverBase {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  solverBase(robotModel& robot, const solverConfig<T>& config) 
      : robot_(robot), config_(config) {
    data_ = std::make_shared<solverData<T>>();
  }
  virtual ~solverBase() {}

  // Virtual functions
  virtual bool initSolver() = 0;
  virtual void updateParam(size_t iter, const Vec7<T>& q, const Vec7<T>& v) = 0;
  virtual Vec7<T> runSolver() = 0;
  virtual void updateResult(bool isLog = false) = 0;

  // Common functions
  const std::shared_ptr<solverData<T>>& getResult() const { return data_; }
  void setTaskTraj(const std::vector<SE3>& ref) { task_traj_ = ref; }

 protected:
  robotModel robot_;
  std::shared_ptr<solverData<T>> data_;
  std::vector<SE3> task_traj_, sliced_traj_;  // reference in EE space
  solverConfig<T> config_;
};

#endif  // SOLVER_BASE_H
