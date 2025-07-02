# Include files
include_directories(".")
include_directories("../../common/")
file(GLOB_RECURSE sources "./*.cpp")

# Compile Crocoddyl with multi-threading support
include(ProcessorCount)
ProcessorCount(NPROCESSOR)
math(EXPR NPROCESSOR ${NPROCESSOR}/4)   # (default) number of cores (cpus/2)
add_definitions(-DNUS_THREADS=${NPROCESSOR})

# Link libraries (CasADi, Pinocchio, Crocoddyl)
add_library(ddpctrl SHARED ${sources})
target_link_libraries(ddpctrl casadi pinocchio::pinocchio crocoddyl)
