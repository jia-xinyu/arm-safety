/*! 
 * @file test_plan_mpc.cpp
 * @brief Test MPC solvers (planning)
 */

// #define CATCH_CONFIG_MAIN  // provide a main(); only define in one cpp file
#include "utilities/catch.hpp"

#include "common/robotModel.h"
#include "common/genTrajectory.h"
#include "controller/ipopt/safeTaskMPC.h"

#ifdef WITH_CROCODDYL
#include "controller/crocoddyl/fddpMPC.h"
#include "controller/crocoddyl/admm/admmMPC.h"
#endif

#include "utilities/utilities_print.h"
#include "utilities/Timer.h"


TEST_CASE ( "collision-free kinematics mpc", "[MPC]" ) {
  std::cout << "\n\n-------Collision-Free Kin MPC-------\n " << std::endl;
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

  // Obstacle
  std::shared_ptr<pinocchio::fcl::Sphere> shape_1(new pinocchio::fcl::Sphere(0.2));
  SE3 Oxyz_1(Mat3<double>::Identity(), Vec3<double>::Ones());
  pinocchio::GeometryObject obstacle_1("ball", 0, shape_1, Oxyz_1);

  pinObstacles obstacles;  obstacles.push_back(obstacle_1);

  // Configuration
  solverConfig<double> config;
  config.dt = dt;  config.N = 10; // predicted horizon
  config.Qe << 1, 1, 1, 1, 1, 1; config.Qef = config.Qe;
  config.Qs = config.Qsf = 1e-5; config.R = 1e-9;
  
  // Build the MPC
  nlpSolver::safeTaskMPC<double> mpc(arm, config, obstacles);
  mpc.initSolver();  mpc.setTaskTraj(ee_traj);


  // Prepare to run
  int iter = 0;
  double moment = 0.;
  double sim_t = 5.;
  int iterBetweenMPC = 1;

  Vec14<double> x0;   // rad, rad/s
  Vec7<double> u0;    // rad/s^2 or N.m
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
    if (mpc.getDynModel()) {
    x0 += arm.continuousDynamics(x0, u0) * dt;
    } else {
    x0 += arm.continuousKinematics(x0, u0) * dt;
    }
    // [Hardware] command and measurement
    // u0 = desired joint torque
    // x0 = measured joint position and velocity

    // For next loop
    iter++;
    moment = iter * dt;
  }

  // After loop
  std::cout << "[safeTaskMPC] Equal sovle time (sec): " << timer.getSeconds()/iter << std::endl;

  Vec3<double> p_final = arm.forwardKinematics( static_cast<Vec7<double>>(x0.head(7)) ).translation();
  pretty_print(p_final, std::cout, "actual EE pos (m)");

  Vec3<double> p_err = p_end - p_final;
  std::cout << "[safeTaskMPC] Final error is: \n" << p_err.norm() << std::endl;
}


#ifdef WITH_CROCODDYL
TEST_CASE ( "crocoddyl-based mpc", "[MPC]" ) {
  std::cout << "\n\n-------Crocoddyl MPC-------\n " << std::endl;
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

  double dt(0.05);
  double Time(5);
  std::vector<SE3> ee_traj = CartesianTrajectory<double>(ee_init, ee_end, Time, dt);

  // Obstacle
  std::shared_ptr<pinocchio::fcl::Sphere> shape_1(new pinocchio::fcl::Sphere(0.2));
  SE3 Oxyz_1(Mat3<double>::Identity(), Vec3<double>::Ones());
  pinocchio::GeometryObject obstacle_1("ball", 0, shape_1, Oxyz_1);

  pinObstacles obstacles;  obstacles.push_back(obstacle_1);

  // Configuration
  solverConfig<double> config;
  config.dt = dt;  config.N = 20; // predicted horizon
  config.Qe << 1, 1, 1, 1, 1, 1; config.Qef = config.Qe;
  config.Qs = config.Qsf = 1e-3; config.R = 1e-9;
  
  // Build the MPC
#if 1
  config.sigma = 2.;
  config.th_primal = 1e-3;  config.th_dual = 1e-3;
  config.max_iter = 100;
  config.ifPrint = false;
  ddpSolver::admmMPC<double> mpc(arm, config, obstacles, q_init);
#else
  config.weight_limit = 1e2;
  config.weight_obstacle = 1e1;
  ddpSolver::fddpMPC<double> mpc(arm, config, obstacles, q_init);
#endif
  mpc.initSolver();  mpc.setTaskTraj(ee_traj);


  // Prepare to run
  int iter = 0;
  double moment = 0.;
  double sim_t = 5.;
  int iterBetweenMPC = 1;

  Vec14<double> x0;   // rad, rad/s
  Vec7<double> u0;    // rad/s^2 or N.m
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
  std::cout << "[fddpMPC] Equal sovle time (sec): " << timer.getSeconds()/iter << std::endl;

  Vec3<double> p_final = arm.forwardKinematics( static_cast<Vec7<double>>(x0.head(7)) ).translation();
  pretty_print(p_final, std::cout, "actual EE pos (m)");

  Vec3<double> p_err = p_end - p_final;
  std::cout << "[fddpMPC] Final error is: \n" << p_err.norm() << std::endl;
}
#endif
