cmake_minimum_required(VERSION 3.0.2)
project(livelybot_bringup)

add_compile_options(-std=c++17 -O2 -Wno-deprecated-declarations)
add_definitions(-DRELEASE)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
  serial
  livelybot_msg
  livelybot_serial
)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs std_msgs serial livelybot_msg livelybot_serial
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(motor_feedback src/motor_feedback.cpp)
target_link_libraries(motor_feedback ${catkin_LIBRARIES})

add_executable(motor_set_zero src/motor_set_zero.cpp)
target_link_libraries(motor_set_zero ${catkin_LIBRARIES})

install(TARGETS motor_feedback motor_set_zero
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
