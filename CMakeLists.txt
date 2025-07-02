cmake_minimum_required(VERSION 3.10)
project(arm-safety)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE "Release")         # Release or Debug
set(CMAKE_CXX_FLAGS "-O3 -ggdb -Wall")  # -Wextra

# Add required dependencies
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIRS})

find_package(casadi REQUIRED)
find_package(hpp-fcl REQUIRED)          # coal 3.0.0
find_package(pinocchio 3.4.0 REQUIRED)

# Add optional dependencies
option(BUILD_WITH_CROCODDYL "enable Crocoddyl library" ON)
option(BUILD_WITH_VISP "enable ViSP library" ON)

if (BUILD_WITH_CROCODDYL)
  find_package(crocoddyl 3.0.0 REQUIRED)
  add_definitions(-DWITH_CROCODDYL)
endif()

if (BUILD_WITH_VISP)
  find_package(VISP 3.6.0 REQUIRED)
  if (VISP_HAVE_REALSENSE2 AND VISP_HAVE_APRILTAG AND VISP_HAVE_X11)
    add_definitions(-DWITH_VISP)
    include_directories(${VISP_INCLUDE_DIRS})
  else ()
    message(FATAL_ERROR "ViSP found, but RealSense2, AprilTag, or X11 is missing!")
  endif()
endif()

# Add ROS dependencies
set(PACKAGES_DEPENDENCIES
    roscpp
    rospy
    franka_core_msgs
    franka_gripper
)
find_package(catkin REQUIRED COMPONENTS
    ${PACKAGES_DEPENDENCIES}
)
catkin_package(
  CATKIN_DEPENDS
    ${PACKAGES_DEPENDENCIES}
)
include_directories(${catkin_INCLUDE_DIRS})

# Define absolute path
add_definitions(-DTHIS_PROJECT="${PROJECT_SOURCE_DIR}")

# Add directories
add_subdirectory(src)

# Include files
include_directories("src/common/")
include_directories("src/controller/")
include_directories("src/interface/")

# Executable file
add_executable(NUSmain src/main.cpp)
target_link_libraries(NUSmain NUSapi)

# Executable file for unknown contacts in simulation
add_executable(sim_contact src/mainSimContact.cpp)
target_link_libraries(sim_contact NUSapi)