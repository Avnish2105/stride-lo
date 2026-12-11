# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
cmake_minimum_required(VERSION 3.16)
project(stride_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(STRIDE_WERROR "Treat warnings as errors" ON)
set(STRIDE_SANITIZER "" CACHE STRING "address | undefined | thread")

find_package(ament_cmake REQUIRED)
find_package(stride_core REQUIRED)          # + stride_target_flags()
find_package(stride_msgs REQUIRED)
find_package(stride_factor REQUIRED)
# Livox CustomMsg input is optional: without livox_ros_driver2 the node takes PointCloud2 only.
option(STRIDE_WITH_LIVOX "Build the Livox CustomMsg input if livox_ros_driver2 is found" ON)
if(STRIDE_WITH_LIVOX)
  find_package(livox_ros_driver2 QUIET)
endif()
if(livox_ros_driver2_FOUND)
  message(STATUS "stride_ros: Livox CustomMsg input enabled")
else()
  message(STATUS "stride_ros: livox_ros_driver2 not used: PointCloud2 input only")
endif()
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

# git SHA for the black box / diagnostics: regenerated on every build (not only at
# configure time, which colcon rarely reruns), rewritten only when it changes.
set(STRIDE_GIT_SHA_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
add_custom_target(stride_git_sha ALL
  COMMAND ${CMAKE_COMMAND} -DSRC=${CMAKE_CURRENT_SOURCE_DIR}
    -DOUT=${STRIDE_GIT_SHA_DIR}/stride_git_sha.h -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/git_sha.cmake
  BYPRODUCTS ${STRIDE_GIT_SHA_DIR}/stride_git_sha.h
  COMMENT "" VERBATIM)

# Conversions, parameters, URDF and black box: shared with stride_tools.
add_library(stride_ros_common SHARED
  src/black_box.cpp
  src/conversions.cpp
  src/params.cpp
  src/urdf_kinematics.cpp
)
target_include_directories(stride_ros_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(stride_ros_common PUBLIC stride_core::stride_core
  ${stride_msgs_TARGETS} ${livox_ros_driver2_TARGETS}
  rclcpp::rclcpp ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS}
  rosbag2_cpp::rosbag2_cpp urdf::urdf yaml-cpp)
stride_target_flags(stride_ros_common)
if(livox_ros_driver2_FOUND)
  target_compile_definitions(stride_ros_common PUBLIC STRIDE_HAVE_LIVOX)
endif()

add_library(lo_node SHARED src/lo_node.cpp)
add_dependencies(lo_node stride_git_sha)
target_include_directories(lo_node PRIVATE ${STRIDE_GIT_SHA_DIR})
target_link_libraries(lo_node PUBLIC stride_ros_common
  rclcpp_lifecycle::rclcpp_lifecycle rclcpp_components::component
  diagnostic_updater::diagnostic_updater ${std_msgs_TARGETS} tf2_ros::tf2_ros)
stride_target_flags(lo_node)
rclcpp_components_register_nodes(lo_node "stride_ros::LoNode")

add_executable(lo_node_main src/lo_node_main.cpp)
set_target_properties(lo_node_main PROPERTIES OUTPUT_NAME lo_node)
target_link_libraries(lo_node_main PRIVATE lo_node)
stride_target_flags(lo_node_main)

add_executable(lo_supervisor src/supervisor.cpp)
target_link_libraries(lo_supervisor PRIVATE rclcpp::rclcpp ${lifecycle_msgs_TARGETS})
stride_target_flags(lo_supervisor)

install(TARGETS stride_ros_common lo_node EXPORT export_lo_ros
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
# LoFactor -> TwistWithCovarianceStamped for EKFs (robot_localization)
add_executable(twist_bridge src/twist_bridge.cpp)
target_link_libraries(twist_bridge PRIVATE stride_factor::stride_factor rclcpp::rclcpp
  ${stride_msgs_TARGETS} ${geometry_msgs_TARGETS})
stride_target_flags(twist_bridge)

install(TARGETS lo_node_main lo_supervisor twist_bridge RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/orin_setup.sh DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions stride_ros_common)
  stride_target_flags(test_conversions)
  # Counting allocations by replacing operator new conflicts with the sanitizers' allocator.
  if(NOT STRIDE_SANITIZER)
    ament_add_gtest(test_pc2_allocations test/test_pc2_allocations.cpp)
    target_link_libraries(test_pc2_allocations stride_ros_common)
    stride_target_flags(test_pc2_allocations)
  endif()
  ament_add_gtest(test_black_box test/test_black_box.cpp TIMEOUT 60)
  target_link_libraries(test_black_box stride_ros_common)
  stride_target_flags(test_black_box)
  ament_add_gtest(test_params test/test_params.cpp)
  target_link_libraries(test_params stride_ros_common)
  stride_target_flags(test_params)
  target_compile_definitions(test_params PRIVATE
    LO_ROS_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  # Every ROS-layer parameter is documented in docs/parameters.md.
  set(STRIDE_PARAMS_DOC ${CMAKE_CURRENT_SOURCE_DIR}/../../docs/parameters.md)
  if(EXISTS ${STRIDE_PARAMS_DOC})
    add_test(NAME ros_params_documented COMMAND ${CMAKE_COMMAND}
      -DSRC=${CMAKE_CURRENT_SOURCE_DIR}/src/lo_node.cpp -DDOC=${STRIDE_PARAMS_DOC}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_ros_params_doc.cmake)
  endif()
endif()

ament_export_targets(export_lo_ros HAS_LIBRARY_TARGET)
ament_export_dependencies(stride_core stride_msgs rclcpp sensor_msgs nav_msgs
  geometry_msgs rosbag2_cpp urdf yaml-cpp)
if(livox_ros_driver2_FOUND)
  ament_export_dependencies(livox_ros_driver2)
endif()
ament_package()
