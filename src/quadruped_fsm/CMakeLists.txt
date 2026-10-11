cmake_minimum_required(VERSION 3.0.2)
project(quadruped_fsm)

add_compile_options(-std=c++17 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES quadruped_fsm
)

add_library(quadruped_fsm
  src/control_state_machine.cpp
  src/joystick_interpreter.cpp
  src/flip_trajectory.cpp
  src/pose_interpolator.cpp
)

target_include_directories(quadruped_fsm
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_compile_features(quadruped_fsm PUBLIC cxx_std_17)

if(CATKIN_ENABLE_TESTING)
  find_package(GTest REQUIRED)
  catkin_add_gtest(quadruped_fsm_tests
    test/control_state_machine_test.cpp
    test/joystick_interpreter_test.cpp
    test/flip_trajectory_test.cpp
    test/pose_interpolator_test.cpp
  )
  if(TARGET quadruped_fsm_tests)
    target_link_libraries(quadruped_fsm_tests quadruped_fsm GTest::Main)
    target_include_directories(quadruped_fsm_tests PRIVATE include)
  endif()
endif()

install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(
  TARGETS quadruped_fsm
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
