/*! 
 * @file hardwareROS.h
 * @brief Interface of Franka Hardware
 */

#ifndef NUS_HARDWARE_ROS_H
#define NUS_HARDWARE_ROS_H

#define TASK_PRIORITY 99  // linux priority, the highest value

#include "commonBridge.h"

// Thread
#include <errno.h>
#include <unistd.h>
#include <sys/syscall.h>
#include "utilities/PeriodicTask.h"

// libfranka
#include <franka/robot.h>
#include <franka/robot_state.h>     // measured
#include <franka/control_types.h>   // desired

// ViSP (optional)
#ifdef WITH_VISP
#include "visp/detectImage.h"
#endif

class hardwareROS : public commonBridge {
 public:
  hardwareROS(ros::NodeHandle &nh, franka::Robot *arm);
  ~hardwareROS() {}

  void setScheduler();
  void init();
  void run();

  // Command & State
  void setHWJointLoop();
  void getHWDataOnce();
  void getHWDataLoop();

 private:
  void logController();
  void moveObstacle();
  void runMPC();

  /* --------------------- Thread --------------------- */
  PeriodicTaskManager taskManager;
#ifdef WITH_VISP
  detectImage imgDetector_;
#endif

  /* -------------------- libfranka -------------------- */
  std::unique_ptr<franka::Robot> armHW_;
};

#endif  // NUS_HARDWARE_ROS_H
