cmake_minimum_required(VERSION 3.16)
project(lo_lio_example)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(STRIDE_WERROR "Treat warnings as errors" ON)
set(STRIDE_SANITIZER "" CACHE STRING "address | undefined | thread")

find_package(ament_cmake REQUIRED)
find_package(lo_core REQUIRED)          # stride_target_flags() only
find_package(lo_msgs REQUIRED)
find_package(lo_gtsam_adapter REQUIRED)
find_package(GTSAM REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Example LIO backend: GTSAM + Eigen (+ the LoFactor message struct through the adapter).
add_library(lo_lio_backend SHARED src/lio_backend.cpp)
target_include_directories(lo_lio_backend PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(lo_lio_backend PUBLIC lo_gtsam_adapter::lo_gtsam_adapter gtsam ${lo_msgs_TARGETS})
stride_target_flags(lo_lio_backend)

add_executable(lio_offline src/lio_offline.cpp)
target_link_libraries(lio_offline PRIVATE lo_lio_backend rclcpp::rclcpp rosbag2_cpp::rosbag2_cpp tf2::tf2
  ${tf2_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})
stride_target_flags(lio_offline)

find_package(tf2_ros REQUIRED)
add_executable(lio_node src/lio_node.cpp)
target_link_libraries(lio_node PRIVATE lo_lio_backend rclcpp::rclcpp tf2_ros::tf2_ros
  ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS})
stride_target_flags(lio_node)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS lo_lio_backend EXPORT export_lo_lio_example
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS lio_offline lio_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lio_backend test/test_lio_backend.cpp TIMEOUT 300)
  target_link_libraries(test_lio_backend lo_lio_backend)
  stride_target_flags(test_lio_backend)
endif()

ament_export_targets(export_lo_lio_example HAS_LIBRARY_TARGET)
ament_export_dependencies(lo_msgs lo_gtsam_adapter GTSAM)
ament_package()
