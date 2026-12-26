cmake_minimum_required(VERSION 3.16)
project(onnx_runtime)

find_package(ament_cmake REQUIRED)

set(ONNX_RUNTIME_ROOT "${CMAKE_CURRENT_SOURCE_DIR}"
    CACHE PATH "ONNX Runtime installation root")
option(ONNX_RUNTIME_REQUIRE_CUDA
  "Require the ONNX Runtime CUDA execution provider" OFF)
set(ONNX_RUNTIME_REQUIRED_ORIN_VERSION "1.31.1")
set(ONNX_RUNTIME_INCLUDE_DIR "${ONNX_RUNTIME_ROOT}/include")
set(ONNX_RUNTIME_LIBRARY "${ONNX_RUNTIME_ROOT}/lib/libonnxruntime.so")
set(ONNX_RUNTIME_PROVIDERS_LIBRARY
    "${ONNX_RUNTIME_ROOT}/lib/libonnxruntime_providers_shared.so")
set(ONNX_RUNTIME_CUDA_PROVIDER_LIBRARY
    "${ONNX_RUNTIME_ROOT}/lib/libonnxruntime_providers_cuda.so")
set(ONNX_RUNTIME_VERSION_FILE "${ONNX_RUNTIME_ROOT}/VERSION_NUMBER")

foreach(_required_path
    "${ONNX_RUNTIME_INCLUDE_DIR}/onnxruntime_c_api.h"
    "${ONNX_RUNTIME_LIBRARY}"
    "${ONNX_RUNTIME_PROVIDERS_LIBRARY}")
  if(NOT EXISTS "${_required_path}")
    message(FATAL_ERROR "ONNX Runtime package is incomplete: expected ${_required_path}")
  endif()
endforeach()
if(ONNX_RUNTIME_REQUIRE_CUDA)
  if(NOT EXISTS "${ONNX_RUNTIME_VERSION_FILE}")
    message(FATAL_ERROR
      "Orin ONNX Runtime root lacks ${ONNX_RUNTIME_VERSION_FILE}; use one complete, versioned CPU+CUDA bundle.")
  endif()
  file(READ "${ONNX_RUNTIME_VERSION_FILE}" ONNX_RUNTIME_SELECTED_VERSION)
  string(STRIP "${ONNX_RUNTIME_SELECTED_VERSION}" ONNX_RUNTIME_SELECTED_VERSION)
  if(NOT "${ONNX_RUNTIME_SELECTED_VERSION}" VERSION_EQUAL
         "${ONNX_RUNTIME_REQUIRED_ORIN_VERSION}")
    message(FATAL_ERROR
      "This workspace requires the validated Orin ONNX Runtime "
      "${ONNX_RUNTIME_REQUIRED_ORIN_VERSION} bundle; ${ONNX_RUNTIME_ROOT} contains "
      "${ONNX_RUNTIME_SELECTED_VERSION}. Do not mix or silently upgrade runtime components.")
  endif()
  if(NOT EXISTS "${ONNX_RUNTIME_CUDA_PROVIDER_LIBRARY}")
    message(FATAL_ERROR
      "Orin visual GPU inference requires ${ONNX_RUNTIME_CUDA_PROVIDER_LIBRARY}. "
      "Set ONNX_RUNTIME_ROOT to one ARM64 ONNX Runtime CPU+CUDA bundle matching JetPack/CUDA.")
  endif()
endif()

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
install(DIRECTORY "${ONNX_RUNTIME_ROOT}/lib/" DESTINATION lib
  FILES_MATCHING PATTERN "libonnxruntime*.so*")
foreach(_metadata_file VERSION_NUMBER LICENSE ThirdPartyNotices.txt)
  if(EXISTS "${ONNX_RUNTIME_ROOT}/${_metadata_file}")
    set(_metadata_source "${ONNX_RUNTIME_ROOT}/${_metadata_file}")
  else()
    set(_metadata_source "${CMAKE_CURRENT_SOURCE_DIR}/${_metadata_file}")
  endif()
  install(FILES "${_metadata_source}"
    DESTINATION share/${PROJECT_NAME}
    RENAME "${_metadata_file}")
endforeach()

install(TARGETS onnx_runtime EXPORT export_${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
