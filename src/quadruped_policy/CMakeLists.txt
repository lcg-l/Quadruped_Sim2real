cmake_minimum_required(VERSION 3.16)
project(quadruped_policy)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
set(QUADRUPED_POLICY_RKNN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../rknn"
    CACHE PATH "RKNN runtime directory (rknn_api.h and librknnrt.so)")
set(_rknn_default OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|arm)" AND
   EXISTS "${QUADRUPED_POLICY_RKNN_DIR}/librknnrt.so")
  set(_rknn_default ON)
endif()
option(QUADRUPED_POLICY_USE_RKNN "Build the ARM/RKNN backend" ${_rknn_default})
add_library(quadruped_policy SHARED src/observation_builder.cpp
  src/observation_history.cpp src/policy_profile.cpp src/rknn_policy_runner.cpp)
if(QUADRUPED_POLICY_USE_RKNN)
  if(NOT EXISTS "${QUADRUPED_POLICY_RKNN_DIR}/rknn_api.h" OR
     NOT EXISTS "${QUADRUPED_POLICY_RKNN_DIR}/librknnrt.so")
    message(FATAL_ERROR "RKNN requested but rknn_api.h/librknnrt.so was not found")
  endif()
  target_compile_definitions(quadruped_policy PRIVATE QUADRUPED_POLICY_USE_RKNN=1)
  target_include_directories(quadruped_policy PRIVATE "${QUADRUPED_POLICY_RKNN_DIR}")
  target_link_libraries(quadruped_policy PRIVATE "${QUADRUPED_POLICY_RKNN_DIR}/librknnrt.so" pthread)
  install(FILES "${QUADRUPED_POLICY_RKNN_DIR}/librknnrt.so" DESTINATION lib)
  set_target_properties(quadruped_policy PROPERTIES INSTALL_RPATH "$ORIGIN")
else()
  target_compile_definitions(quadruped_policy PRIVATE QUADRUPED_POLICY_USE_RKNN=0)
endif()
target_include_directories(quadruped_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS quadruped_policy EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(quadruped_policy_test test/observation_builder_test.cpp
    test/observation_history_test.cpp test/observation_golden_test.cpp test/policy_contract_test.cpp)
  target_link_libraries(quadruped_policy_test quadruped_policy)
endif()
ament_package()
