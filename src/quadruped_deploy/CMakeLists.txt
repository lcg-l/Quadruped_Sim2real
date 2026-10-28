cmake_minimum_required(VERSION 3.16)
project(quadruped_deploy)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(quadruped_deploy_launch)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sim2real_msg REQUIRED)
find_package(livelybot_serial REQUIRED)
find_package(quadruped_policy REQUIRED)
find_package(quadruped_flip_policy REQUIRED)
find_package(quadruped_fsm REQUIRED)
find_package(quadruped_common REQUIRED)
add_library(quadruped_deploy_support SHARED src/command_limiter.cpp
  src/motor_feedback_safety.cpp src/obs_recorder.cpp src/observation_synchronizer.cpp
  src/robot_backend.cpp src/safety_monitor.cpp)
ament_target_dependencies(quadruped_deploy_support rclcpp sensor_msgs geometry_msgs
  sim2real_msg livelybot_serial quadruped_policy quadruped_flip_policy quadruped_fsm quadruped_common)
target_link_libraries(quadruped_deploy_support pthread)
target_include_directories(quadruped_deploy_support PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
add_library(quadruped_imu_calibration STATIC
  src/imu_calibration.cpp src/imu_calibration_ros.cpp)
target_include_directories(quadruped_imu_calibration PUBLIC
  ${EIGEN3_INCLUDE_DIRS}
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(quadruped_imu_calibration yaml-cpp)
ament_target_dependencies(quadruped_imu_calibration rclcpp sensor_msgs)
set_target_properties(quadruped_imu_calibration PROPERTIES POSITION_INDEPENDENT_CODE ON)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS quadruped_deploy_support EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS quadruped_imu_calibration
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp sensor_msgs geometry_msgs sim2real_msg livelybot_serial
  quadruped_policy quadruped_flip_policy quadruped_fsm quadruped_common)
add_executable(quadruped_deploy_node src/quadruped_deploy_node.cpp)
target_link_libraries(quadruped_deploy_node quadruped_deploy_support quadruped_imu_calibration)
install(TARGETS quadruped_deploy_node RUNTIME DESTINATION lib/${PROJECT_NAME})
add_executable(imu_calibration_node src/imu_calibration_node.cpp)
target_link_libraries(imu_calibration_node quadruped_imu_calibration)
ament_target_dependencies(imu_calibration_node rclcpp sensor_msgs)
install(TARGETS imu_calibration_node RUNTIME DESTINATION lib/${PROJECT_NAME})
set(SIM2REAL_CONFIG_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../config"
    CACHE PATH "Path to shared Sim2Real configuration")
set(SIM2REAL_ROBOT_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../robot"
    CACHE PATH "Path to robot-specific Sim2Real configurations")
if(NOT EXISTS "${SIM2REAL_CONFIG_SOURCE_DIR}/hardware.yaml")
  message(FATAL_ERROR "Shared config tree is incomplete: ${SIM2REAL_CONFIG_SOURCE_DIR}")
endif()
install(DIRECTORY "${SIM2REAL_CONFIG_SOURCE_DIR}/" DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY "${SIM2REAL_ROBOT_SOURCE_DIR}/" DESTINATION share/${PROJECT_NAME}/robot)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/joystick_adapter.py DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(joystick_adapter_test test/joystick_adapter_test.py)
  ament_add_pytest_test(launch_config_test test/launch_config_test.py)
  ament_add_pytest_test(ros2_runtime_test test/ros2_runtime_test.py TIMEOUT 60
    ENV "QUADRUPED_DEPLOY_EXECUTABLE=$<TARGET_FILE:quadruped_deploy_node>")
  ament_add_gtest(quadruped_deploy_tests test/command_limiter_test.cpp
    test/deploy_fsm_integration_test.cpp test/obs_recorder_test.cpp
    test/robot_backend_safety_test.cpp test/observation_synchronizer_test.cpp test/safety_monitor_test.cpp)
  target_compile_definitions(quadruped_deploy_tests PRIVATE
    QUADRUPED_DEPLOY_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(quadruped_deploy_tests quadruped_deploy_support)
  ament_add_gtest(imu_calibration_tests test/imu_calibration_test.cpp)
  target_link_libraries(imu_calibration_tests quadruped_imu_calibration)
endif()
ament_package()
