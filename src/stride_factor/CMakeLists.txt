# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
cmake_minimum_required(VERSION 3.16)
project(stride_factor)

# Header-only, Eigen only: use a LoFactor in any estimator (graph, EKF, Ceres) without GTSAM.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(STRIDE_WERROR "Treat warnings as errors" ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(stride_factor INTERFACE)
target_include_directories(stride_factor INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(stride_factor INTERFACE Eigen3::Eigen)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS stride_factor EXPORT export_stride_factor)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(stride_msgs REQUIRED)
  ament_add_gtest(test_factor test/test_factor.cpp TIMEOUT 60)
  target_link_libraries(test_factor stride_factor ${stride_msgs_TARGETS})
  target_compile_options(test_factor PRIVATE -Wall -Wextra -Wpedantic)
  if(STRIDE_WERROR)
    target_compile_options(test_factor PRIVATE -Werror)
  endif()
endif()

ament_export_targets(export_stride_factor)
ament_export_dependencies(Eigen3)
ament_package()
