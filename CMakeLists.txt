cmake_minimum_required(VERSION 3.16)
project(kokalos VERSION 0.1.0 LANGUAGES CXX)

# Two ways to build:
#  * plain CMake + GoogleTest: core library, mock buses and unit tests. Works on
#    any machine (macOS, Linux), no ROS needed.
#  * colcon in a ROS 2 Jazzy workspace: the same, plus the ros2_control plugin
#    (kokalos_hardware/KokalosSystem) and its launch files. Picked automatically when
#    ament_cmake and hardware_interface are found.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)
endif()

option(KOKALOS_BUILD_TESTS "Build the GoogleTest unit tests" ON)
option(KOKALOS_WITH_ROS "Build the ros2_control plugin when ROS 2 is found" ON)

find_package(Threads REQUIRED)

add_library(kokalos_core
  src/myactuator_mit.cpp
  src/feetech_sts.cpp
  src/buses.cpp
  src/mock_buses.cpp
  src/watchdog.cpp
  src/hardware_core.cpp
  src/stop_lease.cpp
)
target_include_directories(kokalos_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(kokalos_core PUBLIC Threads::Threads)

# ---------------------------------------------------------------- ROS 2
set(KOKALOS_ROS OFF)
if(KOKALOS_WITH_ROS)
  find_package(ament_cmake QUIET)
  if(ament_cmake_FOUND)
    find_package(hardware_interface QUIET)
    find_package(pluginlib QUIET)
    find_package(rclcpp QUIET)
    find_package(rclcpp_lifecycle QUIET)
    if(hardware_interface_FOUND AND pluginlib_FOUND AND rclcpp_FOUND AND rclcpp_lifecycle_FOUND)
      set(KOKALOS_ROS ON)
    endif()
  endif()
endif()
message(STATUS "kokalos: ros2_control plugin ${KOKALOS_ROS}")

if(KOKALOS_ROS)
  add_library(kokalos_hardware SHARED ros2/kokalos_system.cpp)
  target_include_directories(kokalos_hardware PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/ros2>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(kokalos_hardware PUBLIC kokalos_core)
  ament_target_dependencies(kokalos_hardware PUBLIC hardware_interface pluginlib rclcpp rclcpp_lifecycle)
  pluginlib_export_plugin_description_file(hardware_interface kokalos_hardware.xml)

  install(TARGETS kokalos_core kokalos_hardware EXPORT export_kokalos
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
  install(DIRECTORY include/ DESTINATION include)
  install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
  ament_export_targets(export_kokalos HAS_LIBRARY_TARGET)
  ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
endif()

# ---------------------------------------------------------------- tests
if(KOKALOS_BUILD_TESTS)
  enable_testing()
  find_package(GTest QUIET)
  if(NOT GTest_FOUND)
    include(FetchContent)
    FetchContent_Declare(googletest
      GIT_REPOSITORY https://github.com/google/googletest.git
      GIT_TAG v1.15.2)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
    add_library(GTest::gtest_main ALIAS gtest_main)
  endif()
  include(GoogleTest)

  add_executable(kokalos_unit_tests
    test/test_myactuator_mit.cpp
    test/test_feetech_sts.cpp
    test/test_bus_load.cpp
    test/test_watchdog.cpp
    test/test_servo_current.cpp
    test/test_hardware_core.cpp)
  target_link_libraries(kokalos_unit_tests PRIVATE kokalos_core GTest::gtest_main)
  gtest_discover_tests(kokalos_unit_tests DISCOVERY_TIMEOUT 30)

  # The real SocketCAN and serial code, through a pty and vcan0 (Linux only).
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(kokalos_linux_bus_tests test/test_linux_buses.cpp)
    target_link_libraries(kokalos_linux_bus_tests PRIVATE kokalos_core GTest::gtest_main util)
    gtest_discover_tests(kokalos_linux_bus_tests DISCOVERY_TIMEOUT 30)
  endif()

  if(KOKALOS_ROS)
    find_package(ros2_control_test_assets QUIET)
    add_executable(kokalos_plugin_test test/test_kokalos_system.cpp)
    target_link_libraries(kokalos_plugin_test PRIVATE kokalos_hardware GTest::gtest_main)
    ament_target_dependencies(kokalos_plugin_test PUBLIC hardware_interface)
    target_compile_definitions(kokalos_plugin_test PRIVATE
      KOKALOS_TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/urdf/kokalos_mock_demo.urdf")
    gtest_discover_tests(kokalos_plugin_test DISCOVERY_TIMEOUT 30)
  endif()
endif()

if(KOKALOS_ROS)
  ament_package()
endif()
