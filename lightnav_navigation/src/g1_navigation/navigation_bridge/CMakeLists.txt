cmake_minimum_required(VERSION 3.8)
project(navigation_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(plan_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

option(BUILD_UNITREE_SDK_BRIDGE "Build the actuator-facing SDK bridge executable" ON)
if(BUILD_UNITREE_SDK_BRIDGE)
find_package(Threads REQUIRED)
set(UNITREE_SDK2_ROOT "" CACHE PATH "Unitree SDK2 root on the target G1")
find_path(UNITREE_INCLUDE_DIR
  NAMES unitree/robot/channel/channel_publisher.hpp unitree/idl/go2/WirelessController_.hpp
  HINTS "${UNITREE_SDK2_ROOT}/include"
  PATHS /usr/local/include
  REQUIRED)
find_library(UNITREE_SDK2_LIBRARY
  NAMES unitree_sdk2
  HINTS "${UNITREE_SDK2_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}"
  PATHS /usr/local/lib
  REQUIRED)
find_path(DDS_INCLUDE_DIR NAMES dds/dds.h PATHS /usr/local/include REQUIRED)
find_path(DDSCXX_INCLUDE_DIR NAMES dds/dds.hpp PATHS /usr/local/include PATH_SUFFIXES ddscxx REQUIRED)
find_library(DDS_LIBRARY NAMES ddsc PATHS /usr/local/lib REQUIRED)
find_library(DDSCXX_LIBRARY NAMES ddscxx PATHS /usr/local/lib REQUIRED)
endif()

add_library(navigation_bridge_core INTERFACE)
target_compile_features(navigation_bridge_core INTERFACE cxx_std_17)
target_include_directories(navigation_bridge_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(navigation_bridge_core INTERFACE plan_interfaces)

add_executable(navigation_bridge_node src/navigation_bridge_node.cpp)
target_compile_features(navigation_bridge_node PRIVATE cxx_std_17)
target_link_libraries(navigation_bridge_node navigation_bridge_core)
ament_target_dependencies(navigation_bridge_node
  diagnostic_msgs plan_interfaces rclcpp std_msgs std_srvs)

if(BUILD_UNITREE_SDK_BRIDGE)
add_executable(navigation_bridge_sdk_node src/navigation_bridge_sdk_node.cpp)
target_compile_features(navigation_bridge_sdk_node PRIVATE cxx_std_17)
target_include_directories(navigation_bridge_sdk_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${UNITREE_INCLUDE_DIR} ${DDS_INCLUDE_DIR} ${DDSCXX_INCLUDE_DIR})
target_link_libraries(navigation_bridge_sdk_node
  ${UNITREE_SDK2_LIBRARY} ${DDSCXX_LIBRARY} ${DDS_LIBRARY} Threads::Threads)
install(TARGETS navigation_bridge_sdk_node DESTINATION lib/${PROJECT_NAME})
endif()

install(TARGETS navigation_bridge_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include launch config
  DESTINATION share/${PROJECT_NAME})

# Standalone ROS launches read the same locomotion configuration as ./astra control.
set(LOCOMOTION_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../../hiking_deploy_g1/instinct_onboard")
ament_python_install_module("${LOCOMOTION_ROOT}/instinct_onboard/policy_config.py"
  DESTINATION_SUFFIX astra_locomotion)
install(FILES "${LOCOMOTION_ROOT}/configs/g1_four_policies.yaml" DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_converter test/test_command_converter.cpp)
  target_include_directories(test_command_converter PRIVATE "${LOCOMOTION_ROOT}/cpp")
  target_link_libraries(test_command_converter navigation_bridge_core)
  ament_target_dependencies(test_command_converter plan_interfaces)
  add_executable(test_manual_gate test/test_manual_gate.cpp)
  target_compile_features(test_manual_gate PRIVATE cxx_std_17)
  target_include_directories(test_manual_gate PRIVATE include)
  add_test(NAME test_manual_gate COMMAND test_manual_gate)
  add_executable(test_outlet_core test/test_outlet_core.cpp)
  target_compile_features(test_outlet_core PRIVATE cxx_std_17)
  target_include_directories(test_outlet_core PRIVATE include)
  add_test(NAME test_outlet_core COMMAND test_outlet_core)
  if(UNIX)
    add_executable(test_unix_receiver test/test_unix_receiver.cpp)
    target_compile_features(test_unix_receiver PRIVATE cxx_std_17)
    target_include_directories(test_unix_receiver PRIVATE include)
    add_test(NAME test_unix_receiver COMMAND test_unix_receiver)
    add_test(NAME test_bridge_socket_claim
      COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/test_bridge_socket_claim.py)
  endif()
endif()

ament_package()
