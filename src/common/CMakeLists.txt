# Include files
include_directories(".")
include_directories("utilities/" )

# Source files (common)
file(GLOB_RECURSE sources "./*.cpp")
add_library(NUSrobot SHARED ${sources})

# Link libraries (Pinocchio)
find_package(pinocchio REQUIRED)
target_link_libraries(NUSrobot pinocchio::pinocchio)
