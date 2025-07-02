# Include files
include_directories(".")
include_directories("../../common/")
file(GLOB_RECURSE sources "./*.cpp")

# Link libraries (CasADi, Pinocchio)
add_library(nlpctrl SHARED ${sources})
target_link_libraries(nlpctrl casadi pinocchio::pinocchio)