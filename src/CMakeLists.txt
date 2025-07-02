# Add directories
add_subdirectory(common)
add_subdirectory(controller)
add_subdirectory(interface) # comment out if you compile using this CMakeList.txt

# Unit test (optional)
option(TEST "enable testing of library" ON)
if(TEST) 
    include_directories(".")
    include_directories("common/")
    include_directories("controller/")
    
    file(GLOB test_sources "test/test_*.cpp")
    add_executable(test_common ${test_sources})
    target_link_libraries(test_common NUSrobot NUSctrl)
endif(TEST)

