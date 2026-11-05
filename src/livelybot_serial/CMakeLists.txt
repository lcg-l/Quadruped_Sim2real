cmake_minimum_required(VERSION 3.16)
project(livelybot_serial)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livelybot_msg REQUIRED)
find_package(serial REQUIRED)
find_package(quadruped_common REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VersionInfo.msg"
)
ament_export_dependencies(rosidl_default_runtime)
find_library(SERIALPORT_LIBRARY serialport REQUIRED)
add_library(livelybot_serial_lib SHARED src/lively_serial.cc
  src/hardware/motor.cc src/hardware/canport.cc src/hardware/canboard.cc
  src/hardware/serial_port_binding.cc src/hardware/robot.cc src/crc/crc8.cc src/crc/crc16.cc)
set_target_properties(livelybot_serial_lib PROPERTIES OUTPUT_NAME livelybot_serial)
ament_target_dependencies(livelybot_serial_lib rclcpp sensor_msgs livelybot_msg serial quadruped_common)
target_link_libraries(livelybot_serial_lib rt pthread ${SERIALPORT_LIBRARY})
target_include_directories(livelybot_serial_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS livelybot_serial_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp sensor_msgs livelybot_msg serial quadruped_common)
ament_package()
