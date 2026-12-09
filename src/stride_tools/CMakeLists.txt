# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
cmake_minimum_required(VERSION 3.16)
project(stride_tools)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(STRIDE_WERROR "Treat warnings as errors" ON)
set(STRIDE_SANITIZER "" CACHE STRING "address | undefined | thread")

find_package(ament_cmake REQUIRED)
find_package(stride_core REQUIRED)
find_package(stride_ros REQUIRED)
find_package(stride_msgs REQUIRED)
find_package(stride_synth REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(lo_replay src/lo_replay.cpp)
target_link_libraries(lo_replay PRIVATE stride_ros::stride_ros_common rosbag2_cpp::rosbag2_cpp tf2::tf2
  ${tf2_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ament_index_cpp::ament_index_cpp)
stride_target_flags(lo_replay)

add_executable(stride_synth_bag src/stride_synth_bag.cpp)
target_link_libraries(stride_synth_bag PRIVATE stride_synth::stride_synth stride_ros::stride_ros_common
  rosbag2_cpp::rosbag2_cpp ${tf2_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})
stride_target_flags(stride_synth_bag)

install(TARGETS lo_replay stride_synth_bag RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  scripts/bag_suite.py
  scripts/evaluate.py
  scripts/fault_inject.py
  scripts/live_check.sh
  scripts/run_fault_suite.sh
  scripts/soak.py
  scripts/time_offset.py
  scripts/to_tum.py
  scripts/trajmath.py
  scripts/benchmark.py
  scripts/rtk_slam_eval.py
  scripts/stride_launcher.py
  scripts/grandtour_convert.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_trajmath test/test_trajmath.py TIMEOUT 60)
endif()

ament_package()
