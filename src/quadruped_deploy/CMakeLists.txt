cmake_minimum_required(VERSION 3.0.2)
project(quadruped_deploy)

add_compile_options(-std=c++17 -O2 -Wall -Wextra -Wpedantic
  -Wno-deprecated-declarations)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  sim2real_msg
  livelybot_serial
  livelybot_msg
  quadruped_policy
  quadruped_fsm
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES quadruped_deploy_support
  CATKIN_DEPENDS roscpp sensor_msgs geometry_msgs sim2real_msg livelybot_serial livelybot_msg quadruped_policy quadruped_fsm
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/../../
)

# livelybot_serial 安装时把头文件放到 install/include/livelybot_serial/{crc,hardware,...}
# 但里面的 .h 互相用 #include "crc16.h"/"motor.h"，需要把这些子目录显式加入搜索路径
foreach(_d ${catkin_INCLUDE_DIRS})
  if(EXISTS "${_d}/livelybot_serial/crc")
    include_directories("${_d}/livelybot_serial/crc")
    include_directories("${_d}/livelybot_serial/hardware")
    include_directories("${_d}/livelybot_serial")
  endif()
endforeach()

add_library(quadruped_deploy_support
  src/command_limiter.cpp
  src/motor_feedback_safety.cpp
  src/obs_recorder.cpp
  src/observation_synchronizer.cpp
  src/robot_backend.cpp
  src/safety_monitor.cpp
)
target_compile_features(quadruped_deploy_support PUBLIC cxx_std_17)
add_dependencies(quadruped_deploy_support ${catkin_EXPORTED_TARGETS})
target_link_libraries(quadruped_deploy_support
  ${catkin_LIBRARIES}
  pthread
)

add_executable(quadruped_deploy_node src/quadruped_deploy_node.cpp)
add_dependencies(quadruped_deploy_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(quadruped_deploy_node
  quadruped_deploy_support
  ${catkin_LIBRARIES}
  pthread
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/joystick_adapter_test.py)
  find_package(GTest REQUIRED)
  catkin_add_gtest(quadruped_deploy_tests
    test/command_limiter_test.cpp
    test/deploy_fsm_integration_test.cpp
    test/obs_recorder_test.cpp
    test/robot_backend_safety_test.cpp
    test/observation_synchronizer_test.cpp
    test/safety_monitor_test.cpp
  )
  if(TARGET quadruped_deploy_tests)
    target_compile_features(quadruped_deploy_tests PRIVATE cxx_std_17)
    target_compile_definitions(quadruped_deploy_tests PRIVATE
      QUADRUPED_DEPLOY_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )
    target_include_directories(quadruped_deploy_tests PRIVATE include)
    target_link_libraries(quadruped_deploy_tests
      quadruped_deploy_support
      ${catkin_LIBRARIES}
      GTest::Main
    )
  endif()
endif()

install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(
  TARGETS quadruped_deploy_support quadruped_deploy_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

set(SIM2REAL_POLICY_SOURCE_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../policy"
  CACHE PATH "Path to the shared Sim2Real policy tree"
)
get_filename_component(SIM2REAL_POLICY_SOURCE_DIR
  "${SIM2REAL_POLICY_SOURCE_DIR}" ABSOLUTE
)
if(NOT EXISTS "${SIM2REAL_POLICY_SOURCE_DIR}/registry.yaml")
  message(FATAL_ERROR
    "Shared policy tree is missing registry.yaml: ${SIM2REAL_POLICY_SOURCE_DIR}")
endif()

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
install(DIRECTORY "${SIM2REAL_POLICY_SOURCE_DIR}/"
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/policy
)

# 同时支持源码、devel 和 install 空间中的手柄节点。
catkin_install_python(PROGRAMS scripts/joystick_adapter.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
