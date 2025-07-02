/*! 
 * @file test_ik.cpp
 * @brief Test IK solvers
 */

#define CATCH_CONFIG_MAIN  // provide a main(); only define in one cpp file
#include "utilities/catch.hpp"

#include "common/robotModel.h"
#include "common/genTrajectory.h"
#include "controller/qpoases/safeIK.h"
#include "controller/qpoases/safeQP.h"

#include "utilities/utilities_print.h"
#include "utilities/Timer.h"


TEST_CASE ( "IK sovler", "[Kinematics]" ) {
  std::cout << "\n\n-------IK sovler-------\n " << std::endl;
  // Build the robot 
  robotModel arm;

  // Desired trajectory
  Vec7<double> q_init, q_end;
  q_init << 0., -45., 0., -135., 0., 90., 45.;  // deg
  q_end << 0., 0., 0., -90., 0., 180., 0.;      // deg
  q_init = q_init*M_PI/180.;
  q_end = q_end*M_PI/180.;
  
  SE3 SE3_init = arm.forwardKinematics(q_init); 
  SE3 SE3_end = arm.forwardKinematics(q_end); 
  std::cout << "Desired SE3: \n" << SE3_end << std::endl;

  // EE trajectory
  double Tf(5.), dt(0.033);
  auto eeTraj = CartesianTrajectory(SE3_init, SE3_end, Tf, dt);

  // Obstacle
  std::shared_ptr<pinocchio::fcl::Sphere> shape_1(new pinocchio::fcl::Sphere(0.2));
  SE3 Oxyz_1(Mat3<double>::Identity(), Vec3<double>::Ones());
  pinocchio::GeometryObject obstacle_1("ball", 0, shape_1, Oxyz_1);

  pinObstacles obstacles;  obstacles.push_back(obstacle_1);

  // Configuration
  solverConfig<double> config;  config.dt = dt;
  config.Qe << 1, 1, 1, 1, 1, 1; config.Qs = 0.1;
  Vec7<double> qDes, q_pre;  q_pre = q_init;


  // --------------------- [1] IK ---------------------
  pinObstacles empty;
  qpSolver::safeIK<double> ik_1(arm, config, empty);  ik_1.initSolver();
  for (size_t i = 0; i < eeTraj.size(); ++i) {
    ik_1.updateParam(eeTraj[i], q_pre);
    qDes = ik_1.runSolver();
    // std::cout << "Avoiding an obstacle costs [" << timer.getSeconds() << "] s" << std::endl;
    q_pre = qDes;
  }
  // Check 
  SE3 SE3_des_1 = arm.forwardKinematics(qDes); 
  std::cout << "\n[IK] Desired SE3 - trajectory tracking: \n" << SE3_des_1 << std::endl;
  CHECK(SE3_des_1.translation().isApprox(SE3_end.translation(), 1e-3));
  

  // --------------------- [2] Safe IK ---------------------
  qpSolver::safeIK<double> ik_2(arm, config, obstacles);  ik_2.initSolver();
  for (size_t i = 0; i < eeTraj.size(); ++i) {
    ik_2.updateParam(eeTraj[i], q_pre);
    Timer timer;
    qDes = ik_2.runSolver();
    // std::cout << "[Safe IK] Avoiding an obstacle costs [" << timer.getSeconds() << "] s" << std::endl;
    q_pre = qDes;
  }
  // Check 
  SE3 SE3_des_2 = arm.forwardKinematics(qDes); 
  std::cout << "\n[Safe IK] Desired SE3 - obstacle avoidance: \n" << SE3_des_2 << std::endl;
  CHECK(SE3_des_2.translation().isApprox(SE3_end.translation(), 1e-3));


  // --------------------- [3] Safe QP ---------------------
  qpSolver::safeQP<double> ik_3(arm, config, obstacles);  ik_3.initSolver();
  for (size_t i = 0; i < eeTraj.size(); ++i) {
    ik_3.updateParam(eeTraj[i], q_pre);
    Timer timer;
    qDes = ik_3.runSolver();
    // std::cout << "[Safe QP] Avoiding an obstacle costs [" << timer.getSeconds() << "] s" << std::endl;
    q_pre = qDes;
  }
  // Check 
  SE3 SE3_des_3 = arm.forwardKinematics(qDes); 
  std::cout << "\n[Safe QP] Desired SE3 - obstacle avoidance: \n" << SE3_des_3 << std::endl;
  CHECK(SE3_des_3.translation().isApprox(SE3_end.translation(), 1e-3));
}
