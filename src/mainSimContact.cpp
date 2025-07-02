/*! 
 * @file mainSimContact.cpp
 * @brief Main function for unknown contacts in simulation
 */

#include <ros/ros.h>
#include "tools/moveGazebo.h"
#include "tools/plotRViz.h"
#include "utilities/utilities_print.h"

int main(int argc, char **argv) {
  // ROS handle
  ros::init(argc, argv, "unknown_contacts");
  ros::NodeHandle nh;

  // Gazebo & RViz
  moveGazebo mover(nh);
  plotRViz plotter(nh);

  /* ------------------------- External force ------------------------- */
  std::vector<double> force_vec(3), pos_vec(3);  double time;  std::string name;
  nh.getParam("name_c", name);
  nh.getParam("force_c", force_vec);
  nh.getParam("pos_c", pos_vec);
  nh.getParam("time_c", time);
  std::cout << "[mainContact] contact on [" << name << "]" << std::endl;

  // In world frame
  Vec3<double> force = Vec3<double>::Map(force_vec.data(), 3);
  Vec3<double> position = Vec3<double>::Map(pos_vec.data(), 3);
  pretty_print(force, std::cout, "[mainContact] contact force (N):");
  pretty_print(position, std::cout, "[mainContact] contact position (m):");

  while(ros::ok()) {
    if (mover.applyWrench(name, force, position, time)) {   // move in Gazebo
      plotter.plotExtForce(position, force);                // plot in RViz

      // Clear the display
      ros::Duration(2).sleep();
      plotter.plotExtForce(Vec3<double>::Zero(), Vec3<double>::Zero());
      break;
    }
  }

  std::cout << "[mainContact] Done. " << std::endl;
  return 0;
}
