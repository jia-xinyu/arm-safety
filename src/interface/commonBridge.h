/*! 
 * @file commonBridge.h
 * @brief Common interface between controllers and robots
 * 
 * Use "panda_simulator" rather than "franka_ros/franka_gazebo" 
 * for simpified interface and fast Python validation
 */

#ifndef NUS_BRIDGE_H
#define NUS_BRIDGE_H

#ifdef WITH_CROCODDYL
#include "crocoddyl/admm/admmMPC.h"
#include "crocoddyl/fddpMPC.h"
#endif

#include "ipopt/safeTaskMPC.h"    // kinematics / dynamics
#include "ipopt/dynMPC.h"         // joint-space / task-space
#include "ipopt/kinMPC.h"         // joint-space / task-space
#include "qpoases/safeIK.h"       // safeIK / safeQP

#include "lowController.h"
#include "externalTorque.h"
#include "robotParameter.h"       // commands and measurements

#include "tools/parseCtrlParam.h" // control parameter
#include "tools/parseEnvParam.h"  // experimental parameter
#include "tools/plotRViz.h"

#include "utilities/Timer.h"
#include "utilities/save_file.h"
#include "utilities/utilities_print.h"

#include <ros/ros.h>

// Solver types
namespace Solver {
  constexpr int admmMPC = 1;      // [Planning] task space, dynamics, admm,
  constexpr int fddpMPC = 2;      // [Planning] task space, dynamics, fddp
  constexpr int dynMPC = 3;       // [Tracking] task space, dynamics
  constexpr int safeKinMPC = 4;   // [Planning] task space, kinematics
  constexpr int kinMPC = 5;       // [Tracking] task space, kinematics
  constexpr int safeIK = 6;
};

// Joint control modes
enum class JointMode {
  Position, Velocity, Torque
};

// Low-level safe modes
enum class lowSafeMode {
  safeContact, replanTraj, excuteTraj, freeTrack
};


class commonBridge {
 public:
  commonBridge(ros::NodeHandle &nh) : nh_(nh) {}
  ~commonBridge() {}

  // Initialization
  void initCommon(const std::string& file_name1, const std::string& file_name2);
  void initMPC();

  // Core functions
  void computeMPC();
  Vec7<double> computeLowCtrl();

  // Log data
  bool plotToRViz();
  void logParameter();
  void logCommandData();

  bool getIsCompleted() const { return isCompleted_; }
  void setIsCompleted(bool status) { isCompleted_ = status; }

 protected:
  ros::NodeHandle nh_;  // for simulation or hw visualization, but NOT used in hw control
  robotModel robot_;
  std::shared_ptr<solverBase<double>> solver_;

  std::unique_ptr<lowController<double>> lowCtrl_;
  std::unique_ptr<externalTorque<double>> contactEstimator_;
  std::unique_ptr<SaveFileManager<double>> saveFileManager_;  // log data
  std::unique_ptr<SaveFileManager<double>> saveParameter_;    // log parameter
  std::unique_ptr<plotRViz> plotRViz_;                        // for RViz

  double dtMPC_, low_dt_;     // high-level, low-level           
  double time_total_;
  std::vector<SE3> poseTraj_; // motion & force trajectory
  std::vector<Vec6<double>> forceTraj_;
  
  int solver_type_;
  int iter_admm_ = 0;         // ADMM iteration, for log
  double t_solve_mpc_ = 0.;   // solution time, for log
  std::shared_ptr<solverData<double>> solverData_;
  
  jointParam<double> jointData_;
  robotParam<double> robotData_;
  parseCtrlParam<double> ctrlParam_;
  parseEnvParam<double> envParam_;

  /* ----------------- Distance (log) ----------------- */
  std::vector<double> distances_; // initialized in "logCommandData()"
  int dist_idx_ = -1; 
  double dist_min_ = 0.;
  double dist_relax_ = 1.;

  /* -------------------- Contact --------------------- */
  Vec7<double> residual_ = Vec7<double>::Zero();
  Vec7<double> tau_ext_ = Vec7<double>::Zero();   // for log
  Vec3<double> fc_ext_ = Vec3<double>::Zero();    // for log
  int valid_count_ = 0;  int index_ = -1;
  lowSafeMode low_mode_;

  /* --------------------- Thread --------------------- */
  // Shared variables for different threads
  Vec7<double> q_des_shared_, q_data_shared_;         // initialized in "initMPC()""
  Vec7<double> v_des_shared_ = Vec7<double>::Zero();
  Vec7<double> v_data_shared_ = Vec7<double>::Zero();
  Vec7<double> tau_des_shared_ = Vec7<double>::Zero();
  Vec7<double> tau_data_shared_ = Vec7<double>::Zero();
  Vec7<double> tau_des_final_ = Vec7<double>::Zero(); // torque sent to motor (with gravity)
  
  SE3 pose_traj_shared_;                              // reference EE pose (for log)
  Vec3<double> p_traj_shared_ = Vec3<double>::Zero(); // reference EE position (for log)
  Vec3<double> p_obs_shared_ = Vec3<double>::Zero();  // dynamic obstacle position

  Vec6<double> F_traj_shared_ = Vec6<double>::Zero(); // reference EE wrench (for log)
  Vec6<double> F_des_shared_ = Vec6<double>::Zero();  // desired EE wrench in MPC (for log)
  Vec6<double> F_ext_shared_ = Vec6<double>::Zero();  // estimated EE wrench (MPC or low, for log)
  Vec6<double> F_data_shared_ = Vec6<double>::Zero(); // measured EE wrench (for log)

 private:
  bool isCompleted_ = false;  // check if the test is completed
};


#endif  // NUS_BRIDGE_H
