cmake_minimum_required(VERSION 3.16)
project(yesense_imu)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(serial REQUIRED)
find_package(quadruped_common REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/YesenseIMUSetting.msg"
  "msg/YesenseImuAllData.msg"
  "msg/YesenseImuCmdResp.msg"
  "msg/YesenseImuEulerAngle.msg"
  "msg/YesenseImuGnssData.msg"
  "msg/YesenseImuGpsData.msg"
  "msg/YesenseImuLocation.msg"
  "msg/YesenseImuMasterGnssData.msg"
  "msg/YesenseImuQuaternion.msg"
  "msg/YesenseImuSensorData.msg"
  "msg/YesenseImuSlaveGnssData.msg"
  "msg/YesenseImuStatus.msg"
  "msg/YesenseImuUtcTime.msg"
  "msg/YesenseImuVelocity.msg"
  DEPENDENCIES geometry_msgs
)
ament_export_dependencies(rosidl_default_runtime)
find_library(SERIALPORT_LIBRARY serialport REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)
add_executable(yesense_imu_node src/yesense_node.cpp src/yesense_driver.cpp src/analysis_data.cpp)
ament_target_dependencies(yesense_imu_node rclcpp geometry_msgs sensor_msgs std_msgs
  nav_msgs visualization_msgs tf2 serial quadruped_common)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(yesense_imu_node "${cpp_typesupport_target}" ${SERIALPORT_LIBRARY} Boost::thread)
install(TARGETS yesense_imu_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
ament_package()
