cmake_minimum_required(VERSION 3.0.2)
project(livelybot_msg)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  std_msgs
  geometry_msgs
  sensor_msgs
)
# 生成 msg 目录中的消息。
add_message_files(
  FILES
  test.msg
  MotorCmd.msg
  MotorState.msg
  HighState.msg
  IMU.msg
  LowCmd.msg
# 消息文件：Message2.msg。
)

# 生成新增消息和服务，并使用此处列出的依赖。
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  sensor_msgs
)

catkin_package(
  CATKIN_DEPENDS
  message_runtime
  std_msgs
  geometry_msgs
  sensor_msgs 
)

# 安装配置。
install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)