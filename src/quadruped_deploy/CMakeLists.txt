cmake_minimum_required(VERSION 3.16)
project(quadruped_deploy)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(quadruped_deploy_launch)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sim2real_msg REQUIRED)
find_package(livelybot_serial REQUIRED)
find_package(quadruped_policy REQUIRED)
find_package(quadruped_flip_policy REQUIRED)
find_package(quadruped_fsm REQUIRED)
find_package(quadruped_common REQUIRED)
find_package(yesense_imu REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
add_library(quadruped_deploy_support SHARED src/command_limiter.cpp
  src/depth_preprocessor.cpp src/motor_feedback_safety.cpp src/obs_recorder.cpp src/observation_synchronizer.cpp
  src/robot_backend.cpp src/safety_monitor.cpp)
ament_target_dependencies(quadruped_deploy_support rclcpp sensor_msgs geometry_msgs
  sim2real_msg livelybot_serial quadruped_policy quadruped_flip_policy quadruped_fsm quadruped_common yesense_imu)
target_link_libraries(quadruped_deploy_support pthread)
target_link_libraries(quadruped_deploy_support ${OpenCV_LIBS})
target_include_directories(quadruped_deploy_support PRIVATE ${OpenCV_INCLUDE_DIRS})
target_include_directories(quadruped_deploy_support PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS quadruped_deploy_support EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp sensor_msgs geometry_msgs sim2real_msg livelybot_serial
  quadruped_policy quadruped_flip_policy quadruped_fsm quadruped_common yesense_imu)
add_executable(quadruped_deploy_node src/quadruped_deploy_node.cpp)
target_link_libraries(quadruped_deploy_node quadruped_deploy_support)
install(TARGETS quadruped_deploy_node RUNTIME DESTINATION lib/${PROJECT_NAME})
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
ament_package()
