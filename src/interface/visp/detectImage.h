/*!
 * @file detectImage.h
 * @brief Detect dynamic obstacles via ViSP
*/

#ifndef DETECT_IMAGE_H
#define DETECT_IMAGE_H

#include "utilities/cppTypes.h"

#include <visp3/core/vpConfig.h>
#include <visp3/io/vpImageIo.h>
#include <visp3/core/vpCameraParameters.h>
#include <visp3/detection/vpDetectorAprilTag.h>
#include <visp3/sensor/vpRealSense2.h>
#include <visp3/gui/vpDisplayX.h>

struct detectImage {
  bool init(const std::string& filename);
  bool update(Mat4<double>& cMo, bool ifPrint = false);

  vpRealSense2 rs;
  vpCameraParameters cam;
  vpImage<unsigned char> image;  vpDisplayX dc;
  std::shared_ptr<vpDetectorAprilTag> detector;
  std::vector<vpHomogeneousMatrix> cMo_vec;
  Mat4<double> fMc;
};

#endif  // DETECT_IMAGE_H
