cmake_minimum_required(VERSION 3.14)
project(autoware_pid_longitudinal_controller)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(fmt REQUIRED)

set(PID_LON_CON_LIB ${PROJECT_NAME}_lib)
ament_auto_add_library(${PID_LON_CON_LIB} SHARED
  DIRECTORY src
)

autoware_agnocast_wrapper_setup(${PID_LON_CON_LIB})

if(BUILD_TESTING)
  set(TEST_LON_SOURCES
    test/test_pid.cpp
    test/test_smooth_stop.cpp
    test/test_longitudinal_controller_utils.cpp
    test/test_pid_longitudinal_controller.cpp
  )
  # test_pid_longitudinal_controller_node.cpp builds an agnocast_wrapper::Node; the gtest main
  # brings up no agnocast context.
  if(NOT (DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1"))
    list(APPEND TEST_LON_SOURCES test/test_pid_longitudinal_controller_node.cpp)
  endif()
  set(TEST_LONGITUDINAL_CONTROLLER_EXE test_longitudinal_controller)
  ament_add_ros_isolated_gtest(${TEST_LONGITUDINAL_CONTROLLER_EXE} ${TEST_LON_SOURCES})
  target_link_libraries(${TEST_LONGITUDINAL_CONTROLLER_EXE} ${PID_LON_CON_LIB})
  ament_target_dependencies(${TEST_LONGITUDINAL_CONTROLLER_EXE} ament_index_cpp)
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  config
)
