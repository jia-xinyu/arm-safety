# Include files
include_directories(".")
include_directories("../common/" )

# Source files
add_library(NUSctrl SHARED lowController.cpp)

# Link libraries
add_subdirectory(ipopt)
add_subdirectory(qpoases)
target_link_libraries(NUSctrl qpctrl nlpctrl)

# Link Crocoddyl
if (BUILD_WITH_CROCODDYL)
  add_subdirectory(crocoddyl)
  target_link_libraries(NUSctrl ddpctrl)
endif()
