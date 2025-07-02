/*!
 * @file detectImage.cpp
 * @brief Detect dynamic obstacles via ViSP
*/

#include "detectImage.h"

/*!
 * Initialize the detector
 * @param filename : cMf.yaml
 */
bool detectImage::init(const std::string& filename) {
  // [1] Set a RealSense camera
  unsigned int width = 640, height = 480;    rs2::config config;
  config.enable_stream(RS2_STREAM_COLOR, width, height, RS2_FORMAT_RGBA8, 30);
  if (!rs.open(config)) {
    throw std::runtime_error("[Image] [ERROR] Failed to open camera.");
  }
  image.init(height, width); 
  rs.acquire(image);  // test

  // [2] Get intrinsic parameters
  cam = rs.getCameraParameters(RS2_STREAM_COLOR, 
    vpCameraParameters::perspectiveProjWithDistortion);

  // [3] Set a AprilTag detector
  bool display_tag = true;    int opt_quad_decimate = 2;
  vpDetectorAprilTag::vpAprilTagFamily tagFamily = 
    vpDetectorAprilTag::TAG_36h11;
  vpDetectorAprilTag::vpPoseEstimationMethod poseEstimationMethod =
    vpDetectorAprilTag::BEST_RESIDUAL_VIRTUAL_VS;
  detector = std::make_shared<vpDetectorAprilTag>(tagFamily);
  detector->setAprilTagPoseEstimationMethod(poseEstimationMethod);
  detector->setDisplayTag(display_tag);
  detector->setAprilTagQuadDecimate(opt_quad_decimate);
  detector->setAprilTagNbThreads(4);

  // [4] Set a displayer
  dc.init(image, 10, 10, "RGB Camera Image");

  // [5] Read extrinsic parameters (cMf - robot base in camera frame)
  vpHomogeneousMatrix P;
  if (!P.loadYAML(filename, P)) {
    throw std::runtime_error("[Image] [ERROR] Failed to load extrinsics (cMf.yaml).");
  }
  Mat4<double> cMf;
  cMf <<  P[0][0], P[0][1], P[0][2], P[0][3], 
          P[1][0], P[1][1], P[1][2], P[1][3], 
          P[2][0], P[2][1], P[2][2], P[2][3], 
          0, 0, 0, 1;

  // fMc - camera in robot base frame
  fMc = cMf.inverse();
  std::cout << "[Image] fMc position (m): [" 
            << fMc(0,3) << ", " 
            << fMc(1,3) << ", " 
            << fMc(2,3) << "]" << std::endl;
  std::cout << "[Image] Loaded ViSP. " << std::endl;
  return true;
}


/*!
 * Get the tag pose (dynamic obstacle)
 * @param cMo : object in camera frame
 * @param ifPrint : if print info (default is false)
 */
bool detectImage::update(Mat4<double>& cMo, bool ifPrint) {
  // Acquire images and display
  rs.acquire(image);
  dc.display(image);
  dc.displayText(image, 15, 15, "NUS ViSP", vpColor::blue);

  // Detect and compute the pose (camera extrinsics)
  const double opt_tagSize = 0.12;
  detector->detect(image, opt_tagSize, cam, cMo_vec);

  if (cMo_vec.size() == 1) {  // only one tag is detected
    vpHomogeneousMatrix& M = cMo_vec.front();
    cMo <<  M[0][0], M[0][1], M[0][2], M[0][3], 
            M[1][0], M[1][1], M[1][2], M[1][3], 
            M[2][0], M[2][1], M[2][2], M[2][3], 
            0, 0, 0, 1;
    if (ifPrint) {
      std::cout << "[Image] cMo position (m): [" 
                << cMo(0,3) << ", " 
                << cMo(1,3) << ", " 
                << cMo(2,3) << "]" << std::endl;
    }
  } else {
    std::cout << "[Image] [Warning] Failed to detect images. Keep cMo. " << std::endl;
    dc.displayText(image, 30, 15, "Lose Tag !!! ", vpColor::red);
    return false;
  }
  dc.flush(image);
  return true;
}
