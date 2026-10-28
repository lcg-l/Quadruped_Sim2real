cmake_minimum_required(VERSION 3.16)
project(quadruped_flip_policy)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)
set(QUADRUPED_FLIP_POLICY_RKNN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../rknn"
    CACHE PATH "RKNN runtime directory for Flip policy")
set(_flip_rknn_default OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|arm)" AND
   EXISTS "${QUADRUPED_FLIP_POLICY_RKNN_DIR}/librknnrt.so")
  set(_flip_rknn_default ON)
endif()
option(QUADRUPED_FLIP_POLICY_USE_RKNN "Build the Flip RKNN backend" ${_flip_rknn_default})

add_library(quadruped_flip_policy SHARED src/flip_rknn_policy_runner.cpp)
if(QUADRUPED_FLIP_POLICY_USE_RKNN)
  if(NOT EXISTS "${QUADRUPED_FLIP_POLICY_RKNN_DIR}/rknn_api.h" OR
     NOT EXISTS "${QUADRUPED_FLIP_POLICY_RKNN_DIR}/librknnrt.so")
    message(FATAL_ERROR "Flip RKNN requested but rknn_api.h/librknnrt.so was not found")
  endif()
  target_compile_definitions(quadruped_flip_policy PRIVATE QUADRUPED_FLIP_POLICY_USE_RKNN=1)
  target_include_directories(quadruped_flip_policy PRIVATE "${QUADRUPED_FLIP_POLICY_RKNN_DIR}")
  target_link_libraries(quadruped_flip_policy PRIVATE "${QUADRUPED_FLIP_POLICY_RKNN_DIR}/librknnrt.so" yaml-cpp pthread)
  install(FILES "${QUADRUPED_FLIP_POLICY_RKNN_DIR}/librknnrt.so" DESTINATION lib)
  set_target_properties(quadruped_flip_policy PROPERTIES INSTALL_RPATH "$ORIGIN")
else()
  target_compile_definitions(quadruped_flip_policy PRIVATE QUADRUPED_FLIP_POLICY_USE_RKNN=0)
  target_link_libraries(quadruped_flip_policy PRIVATE yaml-cpp)
endif()
target_include_directories(quadruped_flip_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS quadruped_flip_policy EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml-cpp)
ament_package()
