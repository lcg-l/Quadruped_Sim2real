cmake_minimum_required(VERSION 3.16)
project(onnx_runtime)

find_package(ament_cmake REQUIRED)

set(ONNX_RUNTIME_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/include"
    CACHE PATH "ONNX Runtime include directory")
set(ONNX_RUNTIME_LIBRARY "${CMAKE_CURRENT_SOURCE_DIR}/lib/libonnxruntime.so"
    CACHE FILEPATH "ONNX Runtime shared library")
set(ONNX_RUNTIME_SONAME_LIBRARY "${CMAKE_CURRENT_SOURCE_DIR}/lib/libonnxruntime.so.1"
    CACHE FILEPATH "ONNX Runtime SONAME library")
set(ONNX_RUNTIME_VERSIONED_LIBRARY
    "${CMAKE_CURRENT_SOURCE_DIR}/lib/libonnxruntime.so.1.31.1"
    CACHE FILEPATH "ONNX Runtime versioned shared library")
set(ONNX_RUNTIME_PROVIDERS_LIBRARY
    "${CMAKE_CURRENT_SOURCE_DIR}/lib/libonnxruntime_providers_shared.so"
    CACHE FILEPATH "ONNX Runtime shared provider library")

foreach(_required_path
    "${ONNX_RUNTIME_INCLUDE_DIR}/onnxruntime_c_api.h"
    "${ONNX_RUNTIME_LIBRARY}"
    "${ONNX_RUNTIME_SONAME_LIBRARY}"
    "${ONNX_RUNTIME_VERSIONED_LIBRARY}"
    "${ONNX_RUNTIME_PROVIDERS_LIBRARY}")
  if(NOT EXISTS "${_required_path}")
    message(FATAL_ERROR "ONNX Runtime package is incomplete: expected ${_required_path}")
  endif()
endforeach()

# Consumers link this interface target to get the vendor headers and runtime.
add_library(onnx_runtime INTERFACE)
target_include_directories(onnx_runtime INTERFACE
  $<BUILD_INTERFACE:${ONNX_RUNTIME_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(onnx_runtime INTERFACE ONNX_RUNTIME_AVAILABLE=1)
target_link_libraries(onnx_runtime INTERFACE
  $<BUILD_INTERFACE:${ONNX_RUNTIME_LIBRARY}>
  $<INSTALL_INTERFACE:$<INSTALL_PREFIX>/lib/libonnxruntime.so>
  dl
  pthread)

install(DIRECTORY "${ONNX_RUNTIME_INCLUDE_DIR}/" DESTINATION include)
install(FILES
  "${ONNX_RUNTIME_LIBRARY}"
  "${ONNX_RUNTIME_SONAME_LIBRARY}"
  "${ONNX_RUNTIME_VERSIONED_LIBRARY}"
  "${ONNX_RUNTIME_PROVIDERS_LIBRARY}"
  DESTINATION lib)
install(FILES
  VERSION_NUMBER
  LICENSE
  ThirdPartyNotices.txt
  DESTINATION share/${PROJECT_NAME})

install(TARGETS onnx_runtime EXPORT export_${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
