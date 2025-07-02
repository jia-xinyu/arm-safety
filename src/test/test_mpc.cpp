/*! 
 * @file test_mpc.cpp
 * @brief Test MPC solvers (tracking)
 */

// #define CATCH_CONFIG_MAIN  // provide a main(); only define in one cpp file
#include "utilities/catch.hpp"

#include "common/robotModel.h"
#include "common/genTrajectory.h"
#include "controller/ipopt/kinMPC.h"
#include "controller/ipopt/dynMPC.h"

#include "utilities/utilities_print.h"
#include "utilities/Timer.h"


TEST_CASE ( "kinematics mpc", "[MPC]" ) {
  std::cout << "\n\n-------Kinematics MPC-------\n " << std::endl;
  // Build the robot 
  robotModel arm;

  // Reference trajectory
  Vec7<double> q_init, q_end;
  q_init << 0., -45., 0., -135., 0., 90., 45.;  // deg
  q_end << 30., 0., 0., -90., 0., 180., 0.;     // deg
  q_init = q_init*M_PI/180.;
  q_end = q_end*M_PI/180.;
  pretty_print(q_end, std::cout, "final joint angle (rad)");

  double dt(0.01);
  double Time(5);
  std::vector<Vec7<double>> q_traj = JointTrajectory<double>(q_init, q_end, Time, dt);

  // Configuration
  solverConfig<double> config;
  config.dt = dt;  config.N = 10; // predicted horizon
  config.Q = config.Qf = 1.; config.R = 1e-3;
  
  // Build the MPC
  nlpSolver::kinMPC<double> mpc(arm, config, true);
  mpc.initSolver();  mpc.setJointTraj(q_traj);


  // Prepare to run
  int iter = 0;
  double moment = 0.;
  double sim_t = 5.;
  int iterBetweenMPC = 1;

  Vec7<double> x0(q_init);  // rad
  Vec7<double> u0;          // rad/s

  Timer timer;
  while (moment < sim_t) {
    // Update parameters
    mpc.updateParam(iter, x0, Vec7<double>::Zero());

    // Solve mpc
    if (iter % iterBetweenMPC == 0 ) {
      u0 = mpc.runSolver();
    }

    // ------------------- Interact with the robot -----------------------
    // [Simulation] euler integrator
    x0 += arm.continuousKinematics(u0) * dt;
    // [Hardware] command and measurement
    // u0 = desired joint velocity
    // x0 = measured joint position

    // For next loop
    iter++;
    moment = iter * dt;
  }

  // After loop
  std::cout << "[kinMPC] Equal sovle time (sec): " << timer.getSeconds()/iter << std::endl;
  
  Vec7<double> q_final = x0;
  pretty_print(x0, std::cout, "actual joint angle (rad)");

  Vec7<double> q_err = q_end - q_final;
  std::cout << "[kinMPC] Final error is: \n" << q_err.norm() << std::endl;
}


TEST_CASE ( "dynamics mpc", "[MPC]" ) {
  std::cout << "\n\n-------Dynamics MPC-------\n " << std::endl;
  // Build the robot 
  robotModel arm;

  // Reference trajectory
  Vec7<double> q_init, q_end;
  q_init << 0., -45., 0., -135., 0., 90., 45.;  // deg
  q_end << 30., 0., 0., -90., 0., 180., 0.;     // deg
  q_init = q_init*M_PI/180.;
  q_end = q_end*M_PI/180.;
  pretty_print(q_end, std::cout, "final joint angle (rad)");

  double dt(0.01);
  double Time(5);
  std::vector<Vec7<double>> q_traj = JointTrajectory<double>(q_init, q_end, Time, dt);

  // Configuration
  solverConfig<double> config;
  config.dt = dt;  config.N = 10; // predicted horizon
  config.Q = config.Qf = 10.; config.R = 1e-9;
  config.Qs = config.Qsf = 1e-2;
  
  // Build the MPC
  nlpSolver::dynMPC<double> mpc(arm, config, true);
  mpc.initSolver();  mpc.setJointTraj(q_traj);


  // Prepare to run
  int iter = 0;
  double moment = 0.;
  double sim_t = 5.;
  int iterBetweenMPC = 1;

  Vec14<double> x0;   // rad
  Vec7<double> u0;    // N.m
  x0 << q_init, Vec7<double>::Zero();

  Timer timer;
  while (moment < sim_t) {
    // Update parameters
    mpc.updateParam(iter, x0.head(7), x0.tail(7));

    // Solve mpc
    if (iter % iterBetweenMPC == 0 ) {
      u0 = mpc.runSolver();
    }

    // ------------------- Interact with the robot -----------------------
    // [Simulation] euler integrator
    x0 += arm.continuousDynamics(x0, u0) * dt;
    // [Hardware] command and measurement
    // u0 = desired joint torque
    // x0 = measured joint position

    // For next loop
    iter++;
    moment = iter * dt;
  }

  // After loop
  std::cout << "[dynMPC] Equal sovle time (sec): " << timer.getSeconds()/iter << std::endl;

  Vec7<double> q_final = x0.head(7);
  pretty_print(q_final, std::cout, "actual joint angle (rad)");

  Vec7<double> q_err = q_end - q_final;
  std::cout << "[dynMPC] Final error is: \n" << q_err.norm() << std::endl;
}


TEST_CASE ( "tasks-space kinematics mpc", "[MPC]" ) {
  std::cout << "\n\n-------Task-Space Kin MPC-------\n " << std::endl;
  // Build the robot 
  robotModel arm;
  
  // Reference trajectory
  Vec7<double> q_init, q_end;
  q_init << 0., -45., 0., -135., 0., 90., 45.;  // deg
  q_end << 30., 0., 0., -90., 0., 180., 0.;     // deg
  q_init = q_init*M_PI/180.;
  q_end = q_end*M_PI/180.;  
  SE3 ee_init = arm.forwardKinematics(q_init);  Vec3<double> p_init = ee_init.translation();
  SE3 ee_end = arm.forwardKinematics(q_end);    Vec3<double> p_end = ee_end.translation();
  pretty_print(p_init, std::cout, "initial EE position (m)");
  pretty_print(p_end, std::cout, "final EE position (m)");

  double dt(0.01);
  double Time(5);
  std::vector<SE3> ee_traj = CartesianTrajectory<double>(ee_init, ee_end, Time, dt);

  // Configuration
  solverConfig<double> config;
  config.dt = dt;  config.N = 10; // predicted horizon
  config.Qe << 1, 1, 1, 1, 1, 1; config.R = 1e-8; 
  config.Qef = config.Qe;
  
  // Build the MPC
  nlpSolver::kinMPC<double> mpc(arm, config);
  mpc.initSolver();  mpc.setTaskTraj(ee_traj);

  
  // Prepare to run
  int iter = 0;
  double moment = 0.;
  double sim_t = 5.;
  int iterBetweenMPC = 1;

  Vec7<double> x0(q_init);  // rad
  Vec7<double> u0;          // rad/s

  Timer timer;
  while (moment < sim_t) {
    // Update parameters
    mpc.updateParam(iter, x0, u0);

    // Solve mpc
    if (iter % iterBetweenMPC == 0 ) {
      u0 = mpc.runSolver();
    }

    // ------------------- Interact with the robot -----------------------
    // [Simulation] euler integrator
    x0 += arm.continuousKinematics(u0) * dt;
    // [Hardware] command and measurement
    // u0 = desired joint velocity
    // x0 = measured joint position

    // For next loop
    iter++;
    moment = iter * dt;
  }

  // After loop
  std::cout << "[kinTaskMPC] Equal sovle time (sec): " << timer.getSeconds()/iter << std::endl;

  Vec3<double> p_final = arm.forwardKinematics(x0).translation();
  pretty_print(p_final, std::cout, "actual EE pos (m)");

  Vec3<double> p_err = p_end - p_final;
  std::cout << "[kinTaskMPC] Final error is: \n" << p_err.norm() << std::endl;
}


TEST_CASE ( "tasks-space dynamics mpc", "[MPC]" ) {
  std::cout << "\n\n-------Task-Space Dyn MPC-------\n " << std::endl;
  // Build the robot 
  robotModel arm;

  // Reference trajectory
  Vec7<double> q_init, q_end;
  q_init << 0., -45., 0., -135., 0., 90., 45.;  // deg
  q_end << 30., 0., 0., -90., 0., 180., 0.;     // deg
  q_init = q_init*M_PI/180.;
  q_end = q_end*M_PI/180.;
  SE3 ee_init = arm.forwardKinematics(q_init);  Vec3<double> p_init = ee_init.translation();
  SE3 ee_end = arm.forwardKinematics(q_end);    Vec3<double> p_end = ee_end.translation();
  pretty_print(p_init, std::cout, "initial EE position (m)");
  pretty_print(p_end, std::cout, "final EE position (m)");

  double dt(0.01);
  double Time(5);
  std::vector<SE3> ee_traj = CartesianTrajectory<double>(ee_init, ee_end, Time, dt);

  // Configuration
  solverConfig<double> config;
  config.dt = dt;  config.N = 10; // predicted horizon
  config.Qe << 1, 1, 1, 1, 1, 1; config.Qef = config.Qe;
  config.Qs = config.Qsf = 1e-5; config.R = 1e-9;
  
  // Build the MPC
  nlpSolver::dynMPC<double> mpc(arm, config);
  mpc.initSolver();  mpc.setTaskTraj(ee_traj);


  // Prepare to run
  int iter = 0;
  double moment = 0.;
  double sim_t = 5.;
  int iterBetweenMPC = 1;

  Vec14<double> x0;   // rad
  Vec7<double> u0;    // N.m
  x0 << q_init, Vec7<double>::Zero();

  Timer timer;
  while (moment < sim_t) {
    // Update parameters
    mpc.updateParam(iter, x0.head(7), x0.tail(7));

    // Solve mpc
    if (iter % iterBetweenMPC == 0 ) {
      u0 = mpc.runSolver();
    }

    // ------------------- Interact with the robot -----------------------
    // [Simulation] euler integrator
    x0 += arm.continuousDynamics(x0, u0) * dt;
    // [Hardware] command and measurement
    // u0 = desired joint torque
    // x0 = measured joint position

    // For next loop
    iter++;
    moment = iter * dt;
  }

  // After loop
  std::cout << "[dynTaskMPC] Equal sovle time (sec): " << timer.getSeconds()/iter << std::endl;

  Vec3<double> p_final = arm.forwardKinematics( static_cast<Vec7<double>>(x0.head(7)) ).translation();
  pretty_print(p_final, std::cout, "actual EE pos (m)");

  Vec3<double> p_err = p_end - p_final;
  std::cout << "[dynTaskMPC] Final error is: \n" << p_err.norm() << std::endl;
}
