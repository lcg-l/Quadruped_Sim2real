cmake_minimum_required(VERSION 3.16)
project(quadruped_fsm)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
add_library(quadruped_fsm SHARED
  src/control_state_machine.cpp src/joystick_interpreter.cpp
  src/flip_trajectory.cpp src/pose_interpolator.cpp)
target_include_directories(quadruped_fsm PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS quadruped_fsm EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(quadruped_fsm_tests
    test/control_state_machine_test.cpp test/joystick_interpreter_test.cpp
    test/flip_trajectory_test.cpp test/pose_interpolator_test.cpp)
  target_link_libraries(quadruped_fsm_tests quadruped_fsm)
endif()
ament_package()
