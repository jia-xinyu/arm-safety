# Include files
include_directories(".")
include_directories("../common/")
include_directories("../controller/")

# Source files (interface)
file(GLOB sources "*.cpp" "tools/*.cpp")
add_library(NUSapi SHARED ${sources})
target_link_libraries(NUSapi NUSrobot NUSctrl pthread ${catkin_LIBRARIES})

# Executable files for ViSP
if (BUILD_WITH_VISP)
  # Library
  add_library(NUSvisp SHARED visp/detectImage.cpp)
  target_link_libraries(NUSapi NUSvisp ${VISP_LIBRARIES})
  # Test
  add_executable(test_detect visp/test_detect.cpp)
  target_link_libraries(test_detect NUSapi)
  # Calibration
  add_executable(visp_image visp/tutorial-franka-acquire-calib-data.cpp)
  add_executable(visp_chess visp/tutorial-chessboard-pose.cpp)
  add_executable(visp_calib visp/tutorial-hand-eye-calibration.cpp)
  target_link_libraries(visp_image ${VISP_LIBRARIES})
  target_link_libraries(visp_chess ${VISP_LIBRARIES})
  target_link_libraries(visp_calib ${VISP_LIBRARIES})
endif()