/*! 
 * @file parseCtrlParam.h
 * @brief Get constants from ROS parameters
 */

#ifndef PARSE_CTRL_PARAM_H
#define PARSE_CTRL_PARAM_H

#include <ros/ros.h>
#include "utilities/cppTypes.h"

/*!
 * Get constants from ROS parameters
 */
template <typename T>
struct parseCtrlParam {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  void parseROSParam(ros::NodeHandle& nh) {
    nh.param("solver_type", solver_type, 4);  // solver type (1-6)
    nh.param("dtMPC", dtMPC, 0.05);           // MPC/IK frequency
    nh.param("dt", dt, 0.001);                // low-level control frequency (torque mode)
    nh.param("if_use_hw", if_use_hw, false);  // check if use hardware (demo_mpc.launch, default NA)

    /* ------------------- MPC (planning - Dyn, ADMM) ------------------- */
    std::vector<T> admm_pos(3), admm_ori(3), admm_pos_f(3), admm_ori_f(3);
    
    // Time step & horizon
    admm.dt = dtMPC;
    nh.param("admm_N", admm.N, 10);

    // Qe weights = (EE pos, EE ori)
    nh.param("admm_pos", admm_pos, {1., 1., 1.});
    nh.param("admm_ori", admm_ori, {1., 1., 1.});

    // Qs weights = (q_smooth, ...)
    nh.param("admm_Qs", admm.Qs, 1e-2);

    // Qef weights = (EE pos, EE ori)
    nh.param("admm_pos_f", admm_pos_f, {1., 1., 1.});
    nh.param("admm_ori_f", admm_ori_f, {1., 1., 1.});

    // Qsf weights = (q_smooth, ...)
    nh.param("admm_Qsf", admm.Qsf, 1e-2);

    // Rtau weights = tau
    nh.param("admm_R", admm.R, 1e-9);

    admm.Qe  << admm_pos[0], admm_pos[1], admm_pos[2], admm_ori[0], admm_ori[1], admm_ori[2];
    admm.Qef << admm_pos_f[0], admm_pos_f[1], admm_pos_f[2], admm_ori_f[0], admm_ori_f[1], admm_ori_f[2];

    // Convergence
    nh.param("admm_sigma", admm.sigma, 2.);
    nh.param("th_primal", admm.th_primal, 1e-3);
    nh.param("th_dual", admm.th_dual, 1e-3);
    nh.param("max_iter", admm.max_iter, 100);
    nh.param("admm_print", admm.ifPrint, 0);
    
    admm.sigma = std::max(admm.sigma, 1e-16); // avoid 0
    

    /* ------------------- MPC (planning - Dyn, FDDP) ------------------- */
    std::vector<T> fddp_pos(3), fddp_ori(3), fddp_pos_f(3), fddp_ori_f(3);
    
    // Time step & horizon
    fddp.dt = dtMPC;
    nh.param("fddp_N", fddp.N, 10);

    // Qe weights = (EE pos, EE ori)
    nh.param("fddp_pos", fddp_pos, {1., 1., 1.});
    nh.param("fddp_ori", fddp_ori, {1., 1., 1.});

    // Qs weights = (q_smooth, ...)
    nh.param("fddp_Qs", fddp.Qs, 1e-2);

    // Qef weights = (EE pos, EE ori)
    nh.param("fddp_pos_f", fddp_pos_f, {1., 1., 1.});
    nh.param("fddp_ori_f", fddp_ori_f, {1., 1., 1.});

    // Qsf weights = (q_smooth, ...)
    nh.param("fddp_Qsf", fddp.Qsf, 1e-2);

    // Rtau weights = tau
    nh.param("fddp_R", fddp.R, 1e-9);

    fddp.Qe  << fddp_pos[0], fddp_pos[1], fddp_pos[2], fddp_ori[0], fddp_ori[1], fddp_ori[2];
    fddp.Qef << fddp_pos_f[0], fddp_pos_f[1], fddp_pos_f[2], fddp_ori_f[0], fddp_ori_f[1], fddp_ori_f[2];

    // Convergence
    nh.param("weight_limit", fddp.weight_limit, 1e2);
    nh.param("weight_obstacle", fddp.weight_obstacle, 1e1);


    /* ------------------- MPC (tracking - Dyn) ------------------- */
    std::vector<T> dyn_pos(3), dyn_ori(3), dyn_pos_f(3), dyn_ori_f(3);
    
    // Time step & horizon
    dyn.dt = dtMPC;
    nh.param("dyn_N", dyn.N, 10);

    // Qe weights = (EE pos, EE ori)
    nh.param("dyn_pos", dyn_pos, {1., 1., 1.});
    nh.param("dyn_ori", dyn_ori, {1., 1., 1.});

    // Qs weights = (q_smooth, ...)
    nh.param("dyn_Qs", dyn.Qs, 1e-2);

    // Qef weights = (EE pos, EE ori)
    nh.param("dyn_pos_f", dyn_pos_f, {1., 1., 1.});
    nh.param("dyn_ori_f", dyn_ori_f, {1., 1., 1.});

    // Qsf weights = (q_smooth, ...)
    nh.param("dyn_Qsf", dyn.Qsf, 1e-2);

    // Rtau weights = tau
    nh.param("dyn_R", dyn.R, 1e-9);

    dyn.Qe  << dyn_pos[0], dyn_pos[1], dyn_pos[2], dyn_ori[0], dyn_ori[1], dyn_ori[2];
    dyn.Qef << dyn_pos_f[0], dyn_pos_f[1], dyn_pos_f[2], dyn_ori_f[0], dyn_ori_f[1], dyn_ori_f[2];


    /* ------------------- MPC (planning - Kin) ------------------- */
    std::vector<T> skin_pos(3), skin_ori(3), skin_pos_f(3), skin_ori_f(3);
    
    // Time step & horizon
    skin.dt = dtMPC;
    nh.param("skin_N", skin.N, 50);

    // Qe weights = (EE pos, EE ori)
    nh.param("skin_pos", skin_pos, {1., 1., 1.});
    nh.param("skin_ori", skin_ori, {1., 1., 1.});

    // Qs weights = (q_smooth, ...)
    nh.param("skin_Qs", skin.Qs, 0.01);

    // Qef weights = (EE pos, EE ori)
    nh.param("skin_pos_f", skin_pos_f, {1., 1., 1.});
    nh.param("skin_ori_f", skin_ori_f, {1., 1., 1.});

    // Qsf weights = (q_smooth, ...)
    nh.param("skin_Qsf", skin.Qsf, 0.1);

    // Racc weights = acceleration
    nh.param("skin_R", skin.R, 1e-9);

    skin.Qe  << skin_pos[0], skin_pos[1], skin_pos[2], skin_ori[0], skin_ori[1], skin_ori[2];
    skin.Qef << skin_pos_f[0], skin_pos_f[1], skin_pos_f[2], skin_ori_f[0], skin_ori_f[1], skin_ori_f[2];

    // [Novelty] Replusion
    nh.param("skin_Kshape", skin.Kshape, 0.);
    nh.param("skin_Kstiff", skin.Kstiff, 0.);
    nh.param("skin_isFull", skin.isFullPose, 0);


   /* ------------------- MPC (tracking - Kin) ------------------- */
    std::vector<T> kin_pos(3), kin_ori(3), kin_pos_f(3), kin_ori_f(3);
    
    // Time step & horizon
    kin.dt = dtMPC;
    nh.param("kin_N", kin.N, 10);

    // Qe weights = (EE pos, EE ori)
    nh.param("kin_pos", kin_pos, {1., 1., 1.});
    nh.param("kin_ori", kin_ori, {1., 1., 1.});

    // Qef weights = (EE pos, EE ori)
    nh.param("kin_pos_f", kin_pos_f, {3., 3., 3.});
    nh.param("kin_ori_f", kin_ori_f, {3., 3., 3.});

    // R weights = velocity
    nh.param("kin_R", kin.R, 1e-2);

    kin.Qe  << kin_pos[0], kin_pos[1], kin_pos[2], kin_ori[0], kin_ori[1], kin_ori[2];
    kin.Qef << kin_pos_f[0], kin_pos_f[1], kin_pos_f[2], kin_ori_f[0], kin_ori_f[1], kin_ori_f[2];

    
    /* ---------------------- IK ---------------------- */
    std::vector<T> ik_pos(3), ik_ori(3);

    // Time step
    ik.dt = dtMPC;

    // EE weights
    nh.param("ik_pos", ik_pos, {1., 1., 1.});
    nh.param("ik_ori", ik_ori, {1., 1., 1.});
      
    // Damping
    nh.param("ik_Qs", ik.Qs, 0.1);

    ik.Qe << ik_pos[0], ik_pos[1], ik_pos[2], ik_ori[0], ik_ori[1], ik_ori[2];


    /* ---------------------- GM observer ---------------------- */
    std::vector<T> tau_ext(7);

    // Collision (N.m)
    nh.param("tau_ext", tau_ext, {100., 100., 100., 100., 100., 100., 100.});
    nh.param("k_filter", k_filter, 0.);         // match to control frequency
    nh.param("force_max", force_max, 0.);       // max contact force (N)
    nh.param("if_print_ext", if_print_ext, 0);  // print contact information

    threshold = Vec7<T>::Map(tau_ext.data(), 7);


    /* ---------------------- PD (joint) ---------------------- */
    std::vector<T> kpAcc(7), kdAcc(7), kpJoint(7), kdJoint(7);

    // Acceleration (inner layer)
    nh.param("kpAcc", kpAcc, {0., 0., 0., 0., 0., 0., 0.});
    nh.param("kdAcc", kdAcc, {0., 0., 0., 0., 0., 0., 0.});

    KpAcc = Vec7<T>::Map(kpAcc.data(), 7);
    KdAcc = Vec7<T>::Map(kdAcc.data(), 7);

    // Joint tracking (outer layer)
    if (if_use_hw) {
      nh.param("kpJoint_hw", kpJoint, {0., 0., 0., 0., 0., 0., 0.});
      nh.param("kdJoint_hw", kdJoint, {0., 0., 0., 0., 0., 0., 0.});
    } else {
      nh.param("kpJoint_sim", kpJoint, {0., 0., 0., 0., 0., 0., 0.});
      nh.param("kdJoint_sim", kdJoint, {0., 0., 0., 0., 0., 0., 0.});
    }
    KpJoint = Vec7<T>::Map(kpJoint.data(), 7);
    KdJoint = Vec7<T>::Map(kdJoint.data(), 7);


    /* ---------------------- PD (task) ---------------------- */
    std::vector<T> K(6), D(6);

    // Task-space acceleration (inner layer)
    nh.param("if_safe_contact", if_safe_contact, 0);  // check if enable safe contact mode
    nh.param("return_time", return_time, 5.);
    nh.param("Ktask", K, {0., 0., 0., 0., 0., 0.});
    nh.param("Dtask", D, {0., 0., 0., 0., 0., 0.});

    Ktask = Vec6<T>::Map(K.data(), 6);
    Dtask = Vec6<T>::Map(D.data(), 6);
  }

  int solver_type;  T dtMPC, dt;  bool if_use_hw;
  solverConfig<T> admm, fddp, dyn, skin, kin, ik;

  Vec7<T> threshold;  T k_filter, force_max;  int if_print_ext; 
  Vec7<T> KpAcc, KdAcc, KpJoint, KdJoint;  Vec6<T> Ktask, Dtask;
  int if_safe_contact;  T return_time;
};

template struct parseCtrlParam<double>;

#endif  // PARSE_CTRL_PARAM_H
