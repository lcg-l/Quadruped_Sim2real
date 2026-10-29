cmake_minimum_required(VERSION 3.16)
project(rknn_runtime)

find_package(ament_cmake REQUIRED)

set(RKNN_RUNTIME_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/rknn"
    CACHE PATH "RKNN runtime directory (rknn_api.h and librknnrt.so)")
set(RKNN_RUNTIME_HEADER "${RKNN_RUNTIME_SOURCE_DIR}/rknn_api.h")
set(RKNN_RUNTIME_LIBRARY "${RKNN_RUNTIME_SOURCE_DIR}/librknnrt.so")

if(NOT EXISTS "${RKNN_RUNTIME_HEADER}" OR NOT EXISTS "${RKNN_RUNTIME_LIBRARY}")
  message(FATAL_ERROR
    "RKNN runtime is incomplete: expected ${RKNN_RUNTIME_HEADER} and ${RKNN_RUNTIME_LIBRARY}")
endif()

# Header-only CMake target for the vendor API plus the shared runtime library.
# Consumers link this target instead of duplicating RKNN paths in each package.
add_library(rknn_runtime INTERFACE)
target_include_directories(rknn_runtime INTERFACE
  $<BUILD_INTERFACE:${RKNN_RUNTIME_SOURCE_DIR}>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(rknn_runtime INTERFACE RKNN_RUNTIME_AVAILABLE=1)
target_link_libraries(rknn_runtime INTERFACE
  $<BUILD_INTERFACE:${RKNN_RUNTIME_LIBRARY}>
  $<INSTALL_INTERFACE:$<INSTALL_PREFIX>/lib/librknnrt.so>
  pthread)

install(FILES "${RKNN_RUNTIME_HEADER}" DESTINATION include)
install(FILES "${RKNN_RUNTIME_LIBRARY}" DESTINATION lib)
if(EXISTS "${RKNN_RUNTIME_SOURCE_DIR}/runtime_version.json")
  install(FILES "${RKNN_RUNTIME_SOURCE_DIR}/runtime_version.json"
    DESTINATION share/${PROJECT_NAME}/rknn)
endif()
install(TARGETS rknn_runtime EXPORT export_${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
