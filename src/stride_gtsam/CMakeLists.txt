# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
cmake_minimum_required(VERSION 3.16)
project(stride_gtsam)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(STRIDE_WERROR "Treat warnings as errors" ON)
set(STRIDE_SANITIZER "" CACHE STRING "address | undefined | thread")

find_package(ament_cmake REQUIRED)
find_package(stride_core REQUIRED)          # stride_target_flags(); stride_core itself only in the tests
find_package(stride_msgs REQUIRED)
find_package(stride_factor REQUIRED)
find_package(GTSAM REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# GTSAM stays out of stride_core (CONTRIBUTING.md rule 4): this package is the only place it is used.
add_library(stride_gtsam SHARED src/adapter.cpp)
target_include_directories(stride_gtsam PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(stride_gtsam PUBLIC gtsam ${stride_msgs_TARGETS} stride_factor::stride_factor)
stride_target_flags(stride_gtsam)

add_executable(lo_graph_demo src/lo_graph_demo.cpp)
target_link_libraries(lo_graph_demo PRIVATE stride_gtsam rclcpp::rclcpp
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})
stride_target_flags(lo_graph_demo)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS stride_gtsam EXPORT export_lo_gtsam_adapter
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS lo_graph_demo DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_adapter test/test_adapter.cpp TIMEOUT 120)
  target_link_libraries(test_adapter stride_gtsam stride_core::stride_core)
  stride_target_flags(test_adapter)
endif()

ament_export_targets(export_lo_gtsam_adapter HAS_LIBRARY_TARGET)
ament_export_dependencies(stride_msgs stride_factor GTSAM)
ament_package()
