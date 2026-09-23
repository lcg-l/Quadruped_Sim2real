cmake_minimum_required(VERSION 3.0.2)
project(livelybot_serial)

add_compile_options(-std=c++17 -Wall -Wextra -Wpedantic -Wno-deprecated-declarations)

# Optional race detector build for the receiver/topology concurrency tests.
# Keep it opt-in because ROS/serial dependencies on the target machine may
# not all be instrumented in a normal deployment build.
option(LIVELYBOT_SERIAL_ENABLE_TSAN
       "Build livelybot_serial and tests with ThreadSanitizer" OFF)
if(LIVELYBOT_SERIAL_ENABLE_TSAN)
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
  set(CMAKE_SHARED_LINKER_FLAGS
      "${CMAKE_SHARED_LINKER_FLAGS} -fsanitize=thread")
  set(CMAKE_EXE_LINKER_FLAGS
      "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=thread")
endif()

# add_definitions(-DDEBUG)

# Find catkin
find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    livelybot_msg  
    serial
    dynamic_reconfigure
    message_generation
)

set(rt_LIBRARIES rt)
set(pthread_LIBRARIES pthread)
set(serial_SRCS
    src/lively_serial.cc
    src/hardware/motor.cc
    src/hardware/canport.cc
    src/hardware/canboard.cc
    src/hardware/serial_port_binding.cc
    src/hardware/robot.cc
    src/crc/crc8.cc
    src/crc/crc16.cc
)


generate_dynamic_reconfigure_options(
  cfg/robot_dynamic_config_20.cfg
)

add_message_files(
  FILES
  VersionInfo.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
    LIBRARIES ${PROJECT_NAME}
    INCLUDE_DIRS include
    DEPENDS rt pthread
    CATKIN_DEPENDS roscpp std_msgs livelybot_msg serial dynamic_reconfigure message_runtime
)
find_library(SERIALPORT_LIBRARY serialport)
if(NOT SERIALPORT_LIBRARY)
  message(FATAL_ERROR "libserialport not found")
endif()

include_directories(
  include
  include/livelybot_serial
  include/livelybot_serial/crc
  include/livelybot_serial/hardware
  ${catkin_INCLUDE_DIRS}
)

add_library(livelybot_serial SHARED ${serial_SRCS})
add_dependencies(livelybot_serial ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencfg ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(livelybot_serial ${catkin_LIBRARIES} rt pthread ${SERIALPORT_LIBRARY})

link_directories(lib)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(livelybot_serial_stop_command_test
    test/stop_command_test.cpp)
  if(TARGET livelybot_serial_stop_command_test)
    target_include_directories(livelybot_serial_stop_command_test PRIVATE
      include
      include/livelybot_serial
      include/livelybot_serial/crc)
    target_link_libraries(livelybot_serial_stop_command_test gtest_main)
  endif()

  catkin_add_gtest(livelybot_serial_motor_snapshot_test
    test/motor_snapshot_test.cpp)
  if(TARGET livelybot_serial_motor_snapshot_test)
    target_include_directories(livelybot_serial_motor_snapshot_test PRIVATE
      include
      include/livelybot_serial
      include/livelybot_serial/crc
      include/livelybot_serial/hardware)
    target_link_libraries(livelybot_serial_motor_snapshot_test
      livelybot_serial ${catkin_LIBRARIES} gtest_main)
  endif()

  catkin_add_gtest(livelybot_serial_transport_test
    test/serial_transport_test.cpp)
  if(TARGET livelybot_serial_transport_test)
    target_include_directories(livelybot_serial_transport_test PRIVATE
      include
      include/livelybot_serial
      include/livelybot_serial/crc
      include/livelybot_serial/hardware)
    target_link_libraries(livelybot_serial_transport_test
      livelybot_serial ${catkin_LIBRARIES} util gtest_main)
  endif()

  catkin_add_gtest(livelybot_serial_transport_safety_test
    test/transport_safety_test.cpp)
  if(TARGET livelybot_serial_transport_safety_test)
    target_include_directories(livelybot_serial_transport_safety_test PRIVATE
      include
      include/livelybot_serial
      include/livelybot_serial/crc
      include/livelybot_serial/hardware)
    target_link_libraries(livelybot_serial_transport_safety_test
      livelybot_serial ${catkin_LIBRARIES} gtest_main)
  endif()

  add_test(NAME livelybot_serial_device_config_validator_test
    COMMAND ${PYTHON_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/test/device_config_validator_test.py)
endif()

install(DIRECTORY cfg/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/cfg
)
install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)
# 安装头文件到 install/include
install(DIRECTORY include/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

install(TARGETS ${PROJECT_NAME}
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
