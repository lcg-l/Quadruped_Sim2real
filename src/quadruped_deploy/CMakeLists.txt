cmake_minimum_required(VERSION 3.0.2)
project(quadruped_deploy)

add_compile_options(-std=c++17 -O2 -Wno-deprecated-declarations)
add_definitions(-DPLATFORM_RK)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  sim2real_msg
  livelybot_serial
)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs geometry_msgs sim2real_msg livelybot_serial
)

# RKNN runtime shipped with this deployment workspace.
set(RKNN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../rknn)
set(RKNN_RUNTIME ${RKNN_DIR}/librknnrt.so)
if(NOT EXISTS ${RKNN_RUNTIME})
  message(FATAL_ERROR
    "Missing RKNN runtime: ${RKNN_RUNTIME}. "
    "Install the runtime matching the target RK3588s before building.")
endif()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${RKNN_DIR}
)

# livelybot_serial headers include sibling headers without a package prefix.
foreach(_d ${catkin_INCLUDE_DIRS})
  if(EXISTS "${_d}/livelybot_serial/crc")
    include_directories("${_d}/livelybot_serial/crc")
    include_directories("${_d}/livelybot_serial/hardware")
    include_directories("${_d}/livelybot_serial")
  endif()
endforeach()

add_executable(quadruped_deploy_node src/quadruped_deploy_node.cpp)
set_target_properties(quadruped_deploy_node PROPERTIES
  BUILD_RPATH "${RKNN_DIR}"
  INSTALL_RPATH "$ORIGIN/.."
)
target_link_libraries(quadruped_deploy_node
  ${catkin_LIBRARIES}
  ${RKNN_RUNTIME}
  pthread
)

install(TARGETS quadruped_deploy_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch policy
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES ${RKNN_RUNTIME}
  DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
