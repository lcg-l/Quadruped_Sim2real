cmake_minimum_required(VERSION 3.10)
project(quadruped_policy)

# The real robot builds this package with ROS1 Noetic/catkin.  A quiet catkin
# lookup also permits the pure C++ unit tests to run on the Ubuntu 22.04
# development host where ROS1 is intentionally not installed.
find_package(catkin QUIET)

set(_rknn_default OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|arm)" AND
   EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../rknn/rknn_api.h" AND
   EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../rknn/librknnrt.so")
  set(_rknn_default ON)
endif()
set(QUADRUPED_POLICY_USE_RKNN ${_rknn_default} CACHE BOOL
    "Build the ARM/RKNN policy backend")

if(catkin_FOUND)
  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES quadruped_policy
  )
endif()

add_library(quadruped_policy
  src/observation_builder.cpp
  src/observation_history.cpp
  src/policy_profile.cpp
  src/rknn_policy_runner.cpp
)

target_compile_features(quadruped_policy PUBLIC cxx_std_17)
target_compile_options(quadruped_policy PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(quadruped_policy
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

if(catkin_FOUND)
  target_include_directories(quadruped_policy PUBLIC ${catkin_INCLUDE_DIRS})
endif()

if(QUADRUPED_POLICY_USE_RKNN)
  set(QUADRUPED_POLICY_RKNN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../rknn")
  if(NOT EXISTS "${QUADRUPED_POLICY_RKNN_DIR}/rknn_api.h" OR
     NOT EXISTS "${QUADRUPED_POLICY_RKNN_DIR}/librknnrt.so")
    message(FATAL_ERROR "RKNN requested but the workspace RKNN SDK was not found")
  endif()
  target_compile_definitions(quadruped_policy PRIVATE QUADRUPED_POLICY_USE_RKNN=1)
  target_include_directories(quadruped_policy PRIVATE ${QUADRUPED_POLICY_RKNN_DIR})
  target_link_libraries(quadruped_policy PUBLIC
    "${QUADRUPED_POLICY_RKNN_DIR}/librknnrt.so"
    pthread
  )
else()
  target_compile_definitions(quadruped_policy PRIVATE QUADRUPED_POLICY_USE_RKNN=0)
endif()

if(catkin_FOUND AND CATKIN_ENABLE_TESTING)
  find_package(GTest REQUIRED)
  catkin_add_gtest(quadruped_policy_test
    test/observation_builder_test.cpp
    test/observation_history_test.cpp
    test/observation_golden_test.cpp
    test/policy_contract_test.cpp
  )
  if(TARGET quadruped_policy_test)
    target_link_libraries(quadruped_policy_test quadruped_policy)
    target_compile_features(quadruped_policy_test PRIVATE cxx_std_17)
  endif()
elseif(NOT catkin_FOUND AND NOT QUADRUPED_POLICY_USE_RKNN)
  # Standalone CMake path used by CI/development hosts without ROS1.
  find_package(GTest QUIET)
  if(GTest_FOUND)
    enable_testing()
    add_executable(quadruped_policy_test
      test/observation_builder_test.cpp
      test/observation_history_test.cpp
      test/observation_golden_test.cpp
      test/policy_contract_test.cpp
    )
    target_compile_features(quadruped_policy_test PRIVATE cxx_std_17)
    target_link_libraries(quadruped_policy_test PRIVATE quadruped_policy GTest::gtest_main)
    add_test(NAME quadruped_policy_test COMMAND quadruped_policy_test)
  else()
    message(STATUS "GTest not found; policy library will still be built")
  endif()
elseif(NOT catkin_FOUND AND QUADRUPED_POLICY_USE_RKNN)
  message(STATUS
    "RKNN is enabled without catkin; standalone host tests are skipped "
    "because the workspace runtime is ARM-only")
endif()

if(catkin_FOUND)
  set(_policy_lib_destination ${CATKIN_PACKAGE_LIB_DESTINATION})
  set(_policy_bin_destination ${CATKIN_PACKAGE_BIN_DESTINATION})
  set(_policy_include_destination ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
else()
  set(_policy_lib_destination lib)
  set(_policy_bin_destination bin)
  set(_policy_include_destination include/${PROJECT_NAME})
endif()

install(TARGETS quadruped_policy
  ARCHIVE DESTINATION ${_policy_lib_destination}
  LIBRARY DESTINATION ${_policy_lib_destination}
  RUNTIME DESTINATION ${_policy_bin_destination}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${_policy_include_destination}
)
