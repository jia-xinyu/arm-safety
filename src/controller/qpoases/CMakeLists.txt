# Include files
include_directories(".")
include_directories("../../common/")
file(GLOB_RECURSE sources "./*.cpp")

# Link libraries (CasADi, Pinocchio, qpOASES)
add_library(qpctrl SHARED ${sources})
target_link_libraries(qpctrl casadi pinocchio::pinocchio qpOASES)