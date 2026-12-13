# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
cmake_minimum_required(VERSION 3.16)
project(stride_synth VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
option(BUILD_TESTING "Build the tests" ON)
option(STRIDE_WERROR "Treat warnings as errors" ON)
set(STRIDE_SANITIZER "" CACHE STRING "address | undefined | thread")

find_package(stride_core REQUIRED)   # also provides stride_target_flags()

add_library(stride_synth SHARED
  src/evaluation.cpp
  src/robot.cpp
  src/runner.cpp
  src/scene.cpp
  src/simulator.cpp
  src/trajectory.cpp
)
target_include_directories(stride_synth PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(stride_synth PUBLIC stride_core::stride_core)
stride_target_flags(stride_synth)

add_executable(stride_synth_run tools/stride_synth_run.cpp)
target_link_libraries(stride_synth_run PRIVATE stride_synth)
stride_target_flags(stride_synth_run)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
install(TARGETS stride_synth EXPORT stride_synthTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS stride_synth_run RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
set(LO_SYNTH_CMAKE_DIR share/stride_synth/cmake)
install(EXPORT stride_synthTargets NAMESPACE stride_synth:: DESTINATION ${LO_SYNTH_CMAKE_DIR})
configure_package_config_file(cmake/stride_synthConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/stride_synthConfig.cmake INSTALL_DESTINATION ${LO_SYNTH_CMAKE_DIR})
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/stride_synthConfigVersion.cmake
  VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/stride_synthConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/stride_synthConfigVersion.cmake DESTINATION ${LO_SYNTH_CMAKE_DIR})
install(FILES package.xml DESTINATION share/stride_synth)

if(BUILD_TESTING)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)
  file(GLOB LO_SYNTH_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/test_*.cpp)
  # Counting allocations by replacing operator new conflicts with the sanitizers' allocator.
  if(STRIDE_SANITIZER)
    list(FILTER LO_SYNTH_TESTS EXCLUDE REGEX "test_allocations")
  endif()
  foreach(test_src ${LO_SYNTH_TESTS})
    get_filename_component(test_name ${test_src} NAME_WE)
    add_executable(${test_name} ${test_src})
    target_link_libraries(${test_name} PRIVATE stride_synth GTest::gtest GTest::gtest_main)
    stride_target_flags(${test_name})
    # `slow` = the synthetic fault suite + nominal accuracy runs (tens of seconds each);
    # `scripts/test.sh --quick` skips them. Allocation and determinism tests always run.
    # One label only: gtest_discover_tests flattens a list-valued property.
    set(test_label synth)
    if(test_name STREQUAL "test_fault_suite" OR test_name STREQUAL "test_long_map_sim" OR
      test_name STREQUAL "test_witness_sim" OR test_name STREQUAL "test_moving_object_sim" OR
      test_name STREQUAL "test_graph_jump_sim" OR test_name STREQUAL "test_moving_init_sim")
      set(test_label slow)
    endif()
    gtest_discover_tests(${test_name} DISCOVERY_MODE PRE_TEST DISCOVERY_TIMEOUT 120
      PROPERTIES TIMEOUT 3600 LABELS ${test_label})
  endforeach()
endif()
