cmake_minimum_required(VERSION 3.16)
project(quadruped_flip_policy)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rknn_runtime REQUIRED)
set(_flip_rknn_default OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|arm)")
  set(_flip_rknn_default ON)
endif()
option(QUADRUPED_FLIP_POLICY_USE_RKNN "Build the Flip RKNN backend" ${_flip_rknn_default})

add_library(quadruped_flip_policy SHARED src/flip_rknn_policy_runner.cpp)
target_link_libraries(quadruped_flip_policy PRIVATE yaml-cpp)
if(QUADRUPED_FLIP_POLICY_USE_RKNN)
  target_compile_definitions(quadruped_flip_policy PRIVATE QUADRUPED_FLIP_POLICY_USE_RKNN=1)
  target_link_libraries(quadruped_flip_policy PRIVATE rknn_runtime::rknn_runtime)
  set_target_properties(quadruped_flip_policy PROPERTIES
    INSTALL_RPATH "$ORIGIN/../../rknn_runtime/lib")
else()
  target_compile_definitions(quadruped_flip_policy PRIVATE QUADRUPED_FLIP_POLICY_USE_RKNN=0)
endif()
target_include_directories(quadruped_flip_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS quadruped_flip_policy EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml-cpp)
ament_export_dependencies(rknn_runtime)
ament_package()
