cmake_minimum_required(VERSION 3.16)
project(quadruped_policy)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)
set(_rknn_default OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|arm)")
  set(_rknn_default ON)
endif()
option(QUADRUPED_POLICY_USE_RKNN "Build the ARM/RKNN backend" ${_rknn_default})

if(QUADRUPED_POLICY_USE_RKNN)
  find_package(rknn_runtime REQUIRED)
endif()

add_library(quadruped_policy SHARED src/handstand_history.cpp src/observation_builder.cpp
  src/observation_history.cpp src/policy_profile.cpp src/rknn_policy_runner.cpp
  src/vision_policy_runner.cpp)
target_link_libraries(quadruped_policy PRIVATE yaml-cpp)
if(QUADRUPED_POLICY_USE_RKNN)
  target_compile_definitions(quadruped_policy PRIVATE QUADRUPED_POLICY_USE_RKNN=1)
  target_link_libraries(quadruped_policy PRIVATE rknn_runtime::rknn_runtime)
  set_target_properties(quadruped_policy PROPERTIES
    INSTALL_RPATH "$ORIGIN/../../rknn_runtime/lib")
else()
  target_compile_definitions(quadruped_policy PRIVATE QUADRUPED_POLICY_USE_RKNN=0)
endif()
set(_policy_install_rpath "")
if(QUADRUPED_POLICY_USE_RKNN)
  list(APPEND _policy_install_rpath "$ORIGIN/../../rknn_runtime/lib")
endif()
if(_policy_install_rpath)
  set_target_properties(quadruped_policy PROPERTIES
    INSTALL_RPATH "${_policy_install_rpath}")
endif()
target_include_directories(quadruped_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS quadruped_policy EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
if(QUADRUPED_POLICY_USE_RKNN)
  ament_export_dependencies(rknn_runtime)
endif()
ament_export_dependencies(yaml-cpp)
ament_package()
