/*! 
 * @file test_detect.cpp
 * @brief Test the image detector
 */

#include "visp/detectImage.h"

int main(int argc, char **argv) {
  std::cout << "[TestViSP] Starting hardware ... " << std::endl;
  
  // Initialize
  detectImage imgDetector;
  std::string file_name = "/log/data/cMf.yaml";
  imgDetector.init(THIS_PROJECT + file_name);

  // Update
  Vec3<double> position;  position << 100., 100., 100.; // far away from the robot
  while (true) {
    Mat4<double> cMo; 
    if (imgDetector.update(cMo)) {
      Mat4<double> fMo = imgDetector.fMc * cMo;  // T_fo = T_fc * T_co
      position << fMo(0,3), fMo(1,3), fMo(2,3);
    } // otherwise keep position

    std::cout << "[TestViSP] Obstacle position (m): [" 
              << position[0] << ", " 
              << position[1] << ", " 
              << position[2] << "] " << std::endl;
    usleep(2e4);   // 50 Hz (1 microsecond = 1e-6 second)
  }
  return 0;
}
