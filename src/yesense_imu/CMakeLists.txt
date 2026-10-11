cmake_minimum_required(VERSION 2.8.3)
project(yesense_imu)

execute_process(COMMAND chmod +x "${CMAKE_CURRENT_SOURCE_DIR}/cfg/Yesense.cfg"
                COMMAND dos2unix "${CMAKE_CURRENT_SOURCE_DIR}/cfg/Yesense.cfg")

# 查找 catkin 宏和库。若使用 find_package(catkin REQUIRED COMPONENTS xyz) 一类 COMPONENTS 列表，也会查找相应 catkin 包。

find_library(SERIALPORT_LIBRARY serialport)
if(NOT SERIALPORT_LIBRARY)
  message(FATAL_ERROR "libserialport not found")
endif() 

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  dynamic_reconfigure
  geometry_msgs
  sensor_msgs
  serial
  std_msgs
  std_srvs
  tf
  message_generation
)

# 生成 msg 目录中的消息。
add_message_files(
  FILES
  YesenseIMUSetting.msg
  YesenseImuEulerAngle.msg
  YesenseImuLocation.msg
  YesenseImuQuaternion.msg
  YesenseImuStatus.msg
  YesenseImuUtcTime.msg
  YesenseImuMasterGnssData.msg
  YesenseImuSlaveGnssData.msg
  YesenseImuGnssData.msg
  YesenseImuGpsData.msg
  YesenseImuSensorData.msg
  YesenseImuAllData.msg
  YesenseImuCmdResp.msg
)

# 动态参数配置。
generate_dynamic_reconfigure_options(
    cfg/Yesense.cfg
)

# 生成新增消息和服务，并使用此处列出的依赖。
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

# catkin 专用配置。catkin_package 宏为包生成 CMake 配置文件，并声明传给依赖项目的内容：INCLUDE_DIRS 为头文件目录；LIBRARIES 为本项目提供且下游需要的库；CATKIN_DEPENDS 为下游也需要的 catkin 包；DEPENDS 为下游也需要的系统依赖。
catkin_package(
# 保留的代码示例（当前未启用）：
# INCLUDE_DIRS include
#  LIBRARIES mpu6050_serial_to_imu
  CATKIN_DEPENDS message_runtime roscpp geometry_msgs sensor_msgs serial std_msgs std_srvs tf using_markers visualization_msgs
# 保留的代码示例（当前未启用）：
# DEPENDS system_lib
)

# 构建配置。

# 指定额外头文件目录。本包目录应位于其他目录之前。示例：include_directories(include)。
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ./src
)

# 声明 C++ 可执行文件。
add_executable(yesense_imu_node 
  src/yesense_driver.cpp
  src/yesense_node.cpp
  src/analysis_data.cpp
)

add_dependencies(yesense_imu_node ${${PROJECT_NAME}_EXPORTTED_TARGETS}
                                  ${catkin_EXPORTED_TARGETS}
                                  ${PROJECT_NAME}_generate_messages_cpp
                                  ${PROJECT_NAME}_gencpp
)

target_link_libraries(yesense_imu_node
  ${catkin_LIBRARIES}
  ${SERIALPORT_LIBRARY}
)

# 添加调试信息。
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -std=c++11")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -g")

# 安装配置。


# 标记需要安装的可执行文件和库。
# install(TARGETS yesense_imu_node
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

install(TARGETS ${PROJECT_NAME}_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
 )
install(DIRECTORY cfg/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/cfg
)

# 保留的代码示例（当前未启用）：
# install (DIRECTORY launch
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

# 保留的代码示例（当前未启用）：
# install (DIRECTORY rviz
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )
