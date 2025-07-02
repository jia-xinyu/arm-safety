/*! 
 * @file commonBridge.cpp
 * @brief Common interface between controllers and robots
 */

#include "commonBridge.h"
#include "genTrajectory.h"
#include "tools/curveTrajectory.h"  // trajectory: circle, Lemniscate of Bernoulli


/*!
 * Initialize common variables
 */
void commonBridge::initCommon(const std::string& file_name1, const std::string& file_name2) {
  // [1] Parse parameters
  ctrlParam_.parseROSParam(nh_);          // controller
  envParam_.parseROSParam(nh_, robot_);   // trajectory, obstacle

  dtMPC_ = ctrlParam_.dtMPC;  // MPC frequency
  low_dt_ = ctrlParam_.dt;    // low-level (1000 Hz)

  // [2] Initialize low-level modules
  contactEstimator_ = std::make_unique<externalTorque<double>>(
      robot_, low_dt_, ctrlParam_.k_filter, ctrlParam_.threshold);
  std::cout << "[Bridge] Low-level: if_safe_contact = [" << ctrlParam_.if_safe_contact 
            << "], dt = [" << low_dt_ << "]." << std::endl; 

  lowCtrl_ = std::make_unique<lowController<double>>(robot_);
  lowCtrl_->setJointGain(ctrlParam_.KpJoint, ctrlParam_.KdJoint); // (outer layer)
  lowCtrl_->setJointAcc(ctrlParam_.KpAcc, ctrlParam_.KdAcc);      // (inner layer) - joint space
  lowCtrl_->setTaskAcc(ctrlParam_.Ktask, ctrlParam_.Dtask);       // (inner layer) - task space
  low_mode_ = lowSafeMode::freeTrack;       // default is free tracking

  // [3] Initialize data loggers
  saveFileManager_ = std::make_unique<SaveFileManager<double>>(file_name1, "/log/data/");
  saveParameter_ = std::make_unique<SaveFileManager<double>>(file_name2, "/log/data/");
  
  // [4] Initialize the RViz plotter
  plotRViz_ = std::make_unique<plotRViz>(nh_);
}


/*!
 * Initialize mpc controllers
 */
void commonBridge::initMPC() {
  // [1] Initialize trajectory points
  std::vector<SE3>& SE3List = envParam_.SE3List;
  std::vector<double>& timeList = envParam_.timeList;

  // [2] Initialize robot commands
  q_des_shared_ = q_data_shared_;

  // Check if initial position = reference position 
  Vec3<double> pos_data = robot_.forwardKinematics(q_data_shared_).translation();
  Vec3<double> pos_ref = SE3List.front().translation();
  if (!pos_data.isApprox(pos_ref, 3e-2)) {    // 0.03 m
    pretty_print(pos_ref, std::cout, "Desired position (m):");
    pretty_print(pos_data, std::cout, "Actual position (m):");
    throw std::runtime_error("[Bridge] [ERROR] Robot state is not initialized.");
  }
  
  // [3] Initialize obstacles
  pinObstacles obstacles;
  if (envParam_.if_env_obs) {
    // Plot environment geometries to RViz
    plotRViz_->plotGeometryGroup(envParam_.geometries);

    // Get obstacles involved in MPC
    for (size_t i = 0; i < envParam_.geometries.size(); ++i){
      if (envParam_.geometries[i].if_obs) {
        obstacles.push_back( envParam_.geometries[i].setPinObstalce() );
      } 
    }
  }
  std::cout << "[Bridge] Obstacle: if_env_obs = [" << envParam_.if_env_obs
            << "], if_dyn_obs = [" << envParam_.if_dyn_obs 
            << "], num_geometries = [" << envParam_.geometries.size()
            << "], num_obstacles = [" << obstacles.size() << "]." << std::endl; 

  // [4] Motion trajectory (curve or line)
  if (nh_.hasParam("if_curve")) {
    int curve_type;   nh_.getParam("curve_type", curve_type);
    poseTraj_ = curveTrajectoryList<double>(nh_, SE3List.front(), dtMPC_, curve_type);
  } else {
    poseTraj_ = TrajectoryList(SE3List, timeList, dtMPC_);  // line (default)
  }

  // Plot target path in RViz
  std::vector<Vec3<double>> posList;
  for (size_t i = 0; i < poseTraj_.size(); ++i)  posList.push_back( poseTraj_[i].translation() );
  plotRViz_->plotTarget( posList );
  
  time_total_ = (poseTraj_.size()-1) * dtMPC_;  // total time

  // [5] Initialize MPC (task space)
  solver_type_ = ctrlParam_.solver_type;
  switch (solver_type_) {
    case Solver::admmMPC:
    case Solver::fddpMPC:
    #if defined(WITH_CROCODDYL)
      if (solver_type_ == Solver::admmMPC) {  // [Planning] dynamics, admm
        solver_ = std::make_shared<ddpSolver::admmMPC<double>>(robot_, ctrlParam_.admm, obstacles, q_data_shared_);
      } else {                                // [Planning] dynamics, fddp
        solver_ = std::make_shared<ddpSolver::fddpMPC<double>>(robot_, ctrlParam_.fddp, obstacles, q_data_shared_);
      }
      break;
    #else
      throw std::runtime_error("[Bridge] [ERROR] Unsupported solver type due to lack of Crocoddyl.");
    #endif

    case Solver::dynMPC:                      // [Tracking] dynamics
      solver_ = std::make_shared<nlpSolver::dynMPC<double>>(robot_, ctrlParam_.dyn);
      break;
    case Solver::safeKinMPC:                  // [Planning] kinematics
      solver_ = std::make_shared<nlpSolver::safeTaskMPC<double>>(robot_, ctrlParam_.skin, obstacles);
      break;
    case Solver::kinMPC:                      // [Tracking] kinematics
      solver_ = std::make_shared<nlpSolver::kinMPC<double>>(robot_, ctrlParam_.kin);
      break;
    case Solver::safeIK:
      solver_ = std::make_shared<qpSolver::safeIK<double>>(robot_, ctrlParam_.ik, obstacles);
      break;
    default:
      throw std::runtime_error("[Bridge] [ERROR] Unsupported solver type: [" + std::to_string(solver_type_) + "].");
  }
  
  solver_->initSolver();
  solver_->setTaskTraj( poseTraj_ );
  solverData_ = solver_->getResult();
}


/*!
 * [Thread 3]: Common computation of MPC
 */
void commonBridge::computeMPC() {
  static int iter(0);

  // [1] Environment (dynamic obstacles, except for FDDP)
  solverData_->updateGeometry(envParam_.geometries);

  // [2] Robot
  if (low_mode_ == lowSafeMode::freeTrack) {
    if (solver_type_ < 6) {
      solver_->updateParam(iter, q_data_shared_, v_data_shared_);
    } else { 
      // IK solvers: last command, NOT data
      solver_->updateParam(iter, q_des_shared_, Vec7<double>::Zero());
    }
    solver_->runSolver();
    solver_->updateResult(true);

    q_des_shared_ = solverData_->cmd.q;
    v_des_shared_ = solverData_->cmd.v;
    tau_des_shared_ = solverData_->cmd.tau;

    // [3] Log for plot
    pose_traj_shared_ = (iter < (int)poseTraj_.size()) ? poseTraj_[iter] : poseTraj_.back();
    p_traj_shared_ = pose_traj_shared_.translation();
    iter_admm_ = solverData_->log.admm_iter;
    t_solve_mpc_ = solverData_->log.t_solve;
    if (solverData_->isObstacle) {
      distances_ = solverData_->log.distances;
      dist_idx_ = solverData_->log.rep.idx;
      dist_min_ = solverData_->log.rep.distMin;
    }
    if (solverData_->isReplusive) {
      dist_relax_ = solverData_->log.rep.relaxCoeff;
    }

  } else {
    iter = iter - 1;        // pause MPC iteration
    // std::cout << "[Bridge] Paused MPC. " << std::endl;
  }
  iter++;

  // If the end-effector is configured correctly, the robot should not move
  static Vec7<double> q_end;
  if (iter*dtMPC_ < time_total_) {
    q_end = q_des_shared_;  // save the last command (if not, the robot will drift due to zero force)
  } else {
    q_des_shared_ = q_end;  v_des_shared_.setZero();
    setIsCompleted(true);   // completed
  }
}


/*!
 * [Thread 4]: Common computation of low-level controllers
 */
Vec7<double> commonBridge::computeLowCtrl() {
  // [1] - Update states from Gazebo or Hardware
  q_data_shared_ = jointData_.q;
  v_data_shared_ = jointData_.v;
  tau_data_shared_ = jointData_.tau;      // for log
  F_data_shared_ = robotData_.ee_wrench;  // for log

  // [2] - Estimate external contacts
  static bool firstRun = true;
  if (firstRun) {
    firstRun = false;
  } else if (tau_des_final_.norm() > 1) {
    residual_ = contactEstimator_->collisionDetection(tau_des_final_, q_data_shared_, v_data_shared_);
  }
  tau_ext_ = contactEstimator_->collisionIsolation(residual_, valid_count_, index_, ctrlParam_.if_print_ext);
  fc_ext_ = contactEstimator_->getContactForce(index_, residual_, q_data_shared_);  // for log
  if (!ctrlParam_.if_safe_contact)  valid_count_ = 0;   // ONLY if the safe mode is enabled

  // [3] - Pack the torque command
  lowCtrl_->cmd.q = q_des_shared_;  lowCtrl_->data.q = q_data_shared_; 
  lowCtrl_->cmd.v = v_des_shared_;  lowCtrl_->data.v = v_data_shared_;
  F_ext_shared_ = F_des_shared_;    // copied from MPC (for log)

  if (solver_type_ < 4) {
    // tau_des_final_ = tau_des_shared_;  // ONLY tau_ff
    tau_des_final_ = tau_des_shared_ + lowCtrl_->PD();

  } else {
    // Compute Jt, Nt
    lowCtrl_->commonPortion();

    // Enable safe contact mode
    static Vec7<double> q_pre, q_contact;  static size_t iter(0);
    static std::vector<Vec7<double>> trajReturn;
    if (valid_count_) {
      q_contact = q_des_shared_;      // last MPC command before contact (unnecessary)
      low_mode_ = lowSafeMode::safeContact;
    }

    /* ----- Flow: safeContact -> replanTraj -> excuteTraj -> freeTrack (default) ----- */ 
    switch (low_mode_) {
      case lowSafeMode::safeContact:
        tau_des_final_ = lowCtrl_->safeContact(index_, residual_, ctrlParam_.force_max);
        low_mode_ = lowSafeMode::replanTraj;
        // std::cout << "[Bridge] Reacted to unknown contact. Waiting to return. " << std::endl;
        break;

      case lowSafeMode::replanTraj:
        trajReturn = JointTrajectory(q_data_shared_, q_contact, ctrlParam_.return_time, low_dt_);
        q_pre = q_data_shared_;   iter = 0;   // reset
        low_mode_ = lowSafeMode::excuteTraj;  // to be excuted

        tau_des_final_ = robot_.inverseDynamics(q_data_shared_, v_data_shared_, Vec7<double>::Zero());
        std::cout << "[Bridge] Replanning trajecotry ... " << std::endl;
        break;

      case lowSafeMode::excuteTraj:
        lowCtrl_->cmd.q = trajReturn[iter];   // replace MPC command
        lowCtrl_->cmd.v = (trajReturn[iter] - q_pre) / low_dt_;
        q_pre = trajReturn[iter];  iter++;    // for next step
        
        tau_des_final_ = lowCtrl_->computedTorquePD();
        if (iter == trajReturn.size()) {
          low_mode_ = lowSafeMode::freeTrack; // completed
          std::cout << "[Bridge] Returned to the previous state. " << std::endl;
        }
        break;

      case lowSafeMode::freeTrack:
        tau_des_final_ = lowCtrl_->computedTorquePD();  // tau_ff + PD
        break;

      default:
        throw std::runtime_error("[Bridge] [ERROR] Unsupported low-level control mode.");
    }
  }

  // [4] - Send the torque command (remove the gravity before sending to motors)
  Vec7<double> tau_motor;
  if (tau_des_final_.norm() < 1e-4) {   // no MPC command
    tau_motor = tau_des_final_;
  } else {
    tau_motor = tau_des_final_ - robot_.gravityVector(q_data_shared_);
  }

  return tau_motor;
}


/* ---------------------- Units : GUI ---------------------- */

/*!
 * [ROS] Send joint torque commands to Gazebo (after "computeMPC()" due to "solverData_")
 */
bool commonBridge::plotToRViz() {
  // [1] Actual path
  SE3 eeSE3 = robot_.forwardKinematics(q_data_shared_);
  plotRViz_->plotActual(eeSE3.translation());

  // [2] EE frame 
  static int iter(0);
  if (iter % 50 == 0) plotRViz_->plotFrames(eeSE3.toHomogeneousMatrix());
  iter++;

  // [3] Predicted path (for mpc)
  if (solver_type_ < 6) {
    std::vector<Vec3<double>> posList;
    for (size_t i = 0; i < solverData_->predict.size(); ++i) {
      posList.push_back( robot_.forwardKinematics(solverData_->predict[i]).translation() );
    }
    plotRViz_->plotPredict(posList);
  }

  // [4] Dynamic obstalces (update frequency > MPC)
  if (envParam_.if_dyn_obs) plotRViz_->plotGeometryGroup(envParam_.geometries);
  
  // [5] Obstacle avoidance
  if (solverData_->isObstacle) {
    // Nearest points (distances)
    std::vector<Vec3<double>> point1, point2;
    solverData_->collision->getPointsList(point1, point2);
    plotRViz_->plotLines(point1, point2);
    
    // Replusive vector on the robot
    if (solverData_->isReplusive) {
      plotRViz_->plotRepForce(point1[solverData_->log.rep.idx], 3.* solverData_->log.rep.vRep);
    }
  }
  return true;
}


/* -------------------- Units : Loggers -------------------- */
/*!
 * [Thread 1]: Log control parameters (once)
 */
void commonBridge::logParameter() {
  static bool firstRun = true;

  if(firstRun) {
  firstRun = false;
  saveParameter_->saveValue(dtMPC_);  saveParameter_->saveValue("dtMPC");
  saveParameter_->saveValue(solver_type_);  saveParameter_->saveValue("solver_type");
    
  saveParameter_->saveValue(ctrlParam_.admm.N);       saveParameter_->saveValue("admm_N");
  saveParameter_->saveVector(ctrlParam_.admm.Qe);     saveParameter_->saveValue("admm_Qe");
  saveParameter_->saveValue(ctrlParam_.admm.Qs);      saveParameter_->saveValue("admm_Qs");
  saveParameter_->saveValue(ctrlParam_.admm.R);       saveParameter_->saveValue("admm_R");
  saveParameter_->saveVector(ctrlParam_.admm.Qef);    saveParameter_->saveValue("admm_Qef");
  saveParameter_->saveValue(ctrlParam_.admm.Qsf);     saveParameter_->saveValue("admm_Qsf");
  saveParameter_->saveValue(ctrlParam_.admm.sigma);     saveParameter_->saveValue("admm_sigma");
  saveParameter_->saveValue(ctrlParam_.admm.th_primal); saveParameter_->saveValue("th_primal");
  saveParameter_->saveValue(ctrlParam_.admm.th_dual);   saveParameter_->saveValue("th_dual");

  saveParameter_->saveValue(ctrlParam_.fddp.N);       saveParameter_->saveValue("fddp_N");
  saveParameter_->saveVector(ctrlParam_.fddp.Qe);     saveParameter_->saveValue("fddp_Qe");
  saveParameter_->saveValue(ctrlParam_.fddp.Qs);      saveParameter_->saveValue("fddp_Qs");
  saveParameter_->saveValue(ctrlParam_.fddp.R);       saveParameter_->saveValue("fddp_R");
  saveParameter_->saveVector(ctrlParam_.fddp.Qef);    saveParameter_->saveValue("fddp_Qef");
  saveParameter_->saveValue(ctrlParam_.fddp.Qsf);     saveParameter_->saveValue("fddp_Qsf");

  saveParameter_->saveValue(ctrlParam_.dyn.N);        saveParameter_->saveValue("dyn_N");
  saveParameter_->saveVector(ctrlParam_.dyn.Qe);      saveParameter_->saveValue("dyn_Qe");
  saveParameter_->saveValue(ctrlParam_.dyn.Qs);       saveParameter_->saveValue("dyn_Qs");
  saveParameter_->saveValue(ctrlParam_.dyn.R);        saveParameter_->saveValue("dyn_R");
  saveParameter_->saveVector(ctrlParam_.dyn.Qef);     saveParameter_->saveValue("dyn_Qef");
  saveParameter_->saveValue(ctrlParam_.dyn.Qsf);      saveParameter_->saveValue("dyn_Qsf");

  saveParameter_->saveValue(ctrlParam_.skin.N);       saveParameter_->saveValue("skin_N");
  saveParameter_->saveVector(ctrlParam_.skin.Qe);     saveParameter_->saveValue("skin_Qe");
  saveParameter_->saveValue(ctrlParam_.skin.Qs);      saveParameter_->saveValue("skin_Qs");
  saveParameter_->saveValue(ctrlParam_.skin.R);       saveParameter_->saveValue("skin_R");
  saveParameter_->saveVector(ctrlParam_.skin.Qef);    saveParameter_->saveValue("skin_Qef");
  saveParameter_->saveValue(ctrlParam_.skin.Qsf);     saveParameter_->saveValue("skin_Qsf");
  saveParameter_->saveValue(ctrlParam_.skin.Kshape);  saveParameter_->saveValue("skin_Kshape");
  saveParameter_->saveValue(ctrlParam_.skin.Kstiff);  saveParameter_->saveValue("skin_Kstiff");
  
  saveParameter_->saveValue(ctrlParam_.kin.N);        saveParameter_->saveValue("kin_N");
  saveParameter_->saveVector(ctrlParam_.kin.Qe);      saveParameter_->saveValue("kin_Qe");
  saveParameter_->saveValue(ctrlParam_.kin.R);        saveParameter_->saveValue("kin_R");
  saveParameter_->saveVector(ctrlParam_.kin.Qef);     saveParameter_->saveValue("kin_Qef");

  saveParameter_->saveVector(ctrlParam_.ik.Qe);       saveParameter_->saveValue("ik_Qe");
  saveParameter_->saveValue(ctrlParam_.ik.Qs);        saveParameter_->saveValue("ik_Qs");
  
  saveParameter_->saveValue("---");
  
  saveParameter_->saveVector(ctrlParam_.threshold);   saveParameter_->saveValue("threshold");
  saveParameter_->saveValue(ctrlParam_.k_filter);     saveParameter_->saveValue("k_filter");
  saveParameter_->saveValue(ctrlParam_.force_max);    saveParameter_->saveValue("force_max");

  saveParameter_->saveVector(ctrlParam_.KpAcc);       saveParameter_->saveValue("KpAcc");
  saveParameter_->saveVector(ctrlParam_.KdAcc);       saveParameter_->saveValue("KdAcc");
  saveParameter_->saveVector(ctrlParam_.KpJoint);     saveParameter_->saveValue("KpJoint");
  saveParameter_->saveVector(ctrlParam_.KdJoint);     saveParameter_->saveValue("KdJoint");

  saveParameter_->saveVector(ctrlParam_.Ktask);       saveParameter_->saveValue("Ktask");
  saveParameter_->saveVector(ctrlParam_.Dtask);       saveParameter_->saveValue("Dtask");
  }
}

/*!
 * [Thread 1]: Log commands and measurements for debug (loop)
 */
void commonBridge::logCommandData() {
  static int iter(0);
  saveFileManager_->saveValue(iter * low_dt_);    // time

  // Joint Command & Joint Data (7x7)
  saveFileManager_->saveVector(q_des_shared_);
  saveFileManager_->saveVector(q_data_shared_);

  saveFileManager_->saveVector(v_des_shared_);
  saveFileManager_->saveVector(v_data_shared_);
  
  saveFileManager_->saveVector(tau_des_shared_);  // MPC torque (with gravity)
  saveFileManager_->saveVector(tau_des_final_);   // torque sent to motor (with gravity)
  saveFileManager_->saveVector(tau_data_shared_); // measured (withtout gravity)

  // External Torque (lowController) (2+7x2+3)
  saveFileManager_->saveValue(valid_count_);      // if collision (1 or 0)
  saveFileManager_->saveValue(index_);            // collision link
  saveFileManager_->saveVector(residual_);        // external tau before threshold
  saveFileManager_->saveVector(tau_ext_);         // external tau after threshold
  saveFileManager_->saveVector(fc_ext_);          // external contact force (3x1)

  // Collision Distance (MPC) (3+10)
  saveFileManager_->saveValue(dist_idx_);         // index of the closest collision pair
  saveFileManager_->saveValue(dist_min_);         // min distance
  saveFileManager_->saveValue(dist_relax_);       // relax coefficient (default = 1)
  saveFileManager_->saveVector(distances_);       // distances of all collision pairs
  if (distances_.size() < 10)                     // size of distances = 10 for plot
  { std::vector<double> tmp(10-distances_.size(), 0.);  saveFileManager_->saveVector(tmp); }

  // Reference trajectory (3+3)
  saveFileManager_->saveVector(p_traj_shared_);   // reference EE position
  saveFileManager_->saveVector(p_obs_shared_);    // dynamic obstacle position [TODO]

  // Force trajectory (6x3)
  saveFileManager_->saveVector(F_traj_shared_);   // reference EE wrench (6x1)
  saveFileManager_->saveVector(F_ext_shared_);    // estimated EE wrench (MPC or low, 6x1)
  saveFileManager_->saveVector(F_data_shared_);   // measured EE wrench (6x1)

  // ADMM iteration + MPC solution time (2)
  saveFileManager_->saveValue(iter_admm_);
  saveFileManager_->saveValue(t_solve_mpc_);
  
  saveFileManager_->saveValue("Done");

  iter++;
}
