cmake_minimum_required(VERSION 3.8)
project(navigation_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(plan_interfaces REQUIRED)
find_package(point_lio_enhance REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)
find_package(jsoncpp CONFIG REQUIRED)

option(BUILD_UNITREE_SDK_BRIDGE "Build the actuator-facing SDK bridge executable" ON)
if(BUILD_UNITREE_SDK_BRIDGE OR BUILD_TESTING)
  find_package(urdfdom REQUIRED)
  add_library(g1_arm_gravity STATIC src/arm_gravity.cpp)
  target_compile_features(g1_arm_gravity PUBLIC cxx_std_17)
  target_include_directories(g1_arm_gravity PUBLIC include PRIVATE ${urdfdom_INCLUDE_DIRS})
  target_link_libraries(g1_arm_gravity PUBLIC jsoncpp_lib PRIVATE ${urdfdom_LIBRARIES})
endif()
if(BUILD_UNITREE_SDK_BRIDGE)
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
target_link_libraries(navigation_bridge_node navigation_bridge_core jsoncpp_lib)
ament_target_dependencies(navigation_bridge_node
  diagnostic_msgs nav_msgs plan_interfaces rclcpp std_msgs std_srvs)

add_executable(relative_goal_bridge src/relative_goal_bridge_node.cpp)
target_compile_features(relative_goal_bridge PRIVATE cxx_std_17)
target_include_directories(relative_goal_bridge PRIVATE include)
ament_target_dependencies(relative_goal_bridge geometry_msgs nav_msgs plan_interfaces rclcpp rcl_interfaces)

add_executable(waypoint_queue src/waypoint_queue_node.cpp)
target_compile_features(waypoint_queue PRIVATE cxx_std_17)
target_include_directories(waypoint_queue PRIVATE include)
ament_target_dependencies(waypoint_queue geometry_msgs nav_msgs plan_interfaces point_lio_enhance rclcpp rcl_interfaces std_msgs std_srvs)
target_link_libraries(waypoint_queue jsoncpp_lib)

if(BUILD_UNITREE_SDK_BRIDGE)
add_executable(navigation_bridge_sdk_node src/navigation_bridge_sdk_node.cpp)
target_compile_features(navigation_bridge_sdk_node PRIVATE cxx_std_17)
target_include_directories(navigation_bridge_sdk_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${UNITREE_INCLUDE_DIR} ${DDS_INCLUDE_DIR} ${DDSCXX_INCLUDE_DIR})
target_link_libraries(navigation_bridge_sdk_node
  ${UNITREE_SDK2_LIBRARY} ${DDSCXX_LIBRARY} ${DDS_LIBRARY} Threads::Threads)
install(TARGETS navigation_bridge_sdk_node DESTINATION lib/${PROJECT_NAME})
# Arm outlet for the official controller: rt/arm_sdk publisher behind its own local socket.
add_executable(g1_arm_sdk_node src/g1_arm_sdk_node.cpp)
target_compile_features(g1_arm_sdk_node PRIVATE cxx_std_17)
target_include_directories(g1_arm_sdk_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${UNITREE_INCLUDE_DIR} ${DDS_INCLUDE_DIR} ${DDSCXX_INCLUDE_DIR})
target_link_libraries(g1_arm_sdk_node
  ${UNITREE_SDK2_LIBRARY} ${DDSCXX_LIBRARY} ${DDS_LIBRARY} jsoncpp_lib Threads::Threads g1_arm_gravity)
install(TARGETS g1_arm_sdk_node DESTINATION lib/${PROJECT_NAME})
endif()

install(TARGETS navigation_bridge_node relative_goal_bridge waypoint_queue
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_converter test/test_command_converter.cpp)
  target_link_libraries(test_command_converter navigation_bridge_core)
  ament_target_dependencies(test_command_converter plan_interfaces)
  add_executable(test_relative_goal test/test_relative_goal.cpp)
  target_compile_features(test_relative_goal PRIVATE cxx_std_17)
  target_include_directories(test_relative_goal PRIVATE include)
  add_test(NAME test_relative_goal COMMAND test_relative_goal)
  add_executable(test_manual_gate test/test_manual_gate.cpp)
  target_compile_features(test_manual_gate PRIVATE cxx_std_17)
  target_include_directories(test_manual_gate PRIVATE include)
  add_test(NAME test_manual_gate COMMAND test_manual_gate)
  add_executable(test_outlet_core test/test_outlet_core.cpp)
  target_compile_features(test_outlet_core PRIVATE cxx_std_17)
  target_include_directories(test_outlet_core PRIVATE include)
  add_test(NAME test_outlet_core COMMAND test_outlet_core)
  add_executable(test_loco_sink test/test_loco_sink.cpp)
  target_compile_features(test_loco_sink PRIVATE cxx_std_17)
  target_include_directories(test_loco_sink PRIVATE include)
  target_link_libraries(test_loco_sink Threads::Threads)
  add_test(NAME test_loco_sink COMMAND test_loco_sink)
  add_executable(test_pelvis_motion test/test_pelvis_motion.cpp)
  target_compile_features(test_pelvis_motion PRIVATE cxx_std_17)
  target_include_directories(test_pelvis_motion PRIVATE include)
  add_test(NAME test_pelvis_motion COMMAND test_pelvis_motion)
  add_executable(test_arm_kinematics test/test_arm_kinematics.cpp)
  target_compile_features(test_arm_kinematics PRIVATE cxx_std_17)
  target_compile_options(test_arm_kinematics PRIVATE -UNDEBUG)
  target_include_directories(test_arm_kinematics PRIVATE include)
  target_link_libraries(test_arm_kinematics jsoncpp_lib)
  add_test(NAME test_arm_kinematics COMMAND test_arm_kinematics
    ${CMAKE_CURRENT_SOURCE_DIR}/config/g1_arm_model.json
    ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/arm_kinematics_cases.json)
  add_executable(test_arm_gravity test/test_arm_gravity.cpp)
  target_compile_options(test_arm_gravity PRIVATE -UNDEBUG)
  target_link_libraries(test_arm_gravity g1_arm_gravity)
  add_test(NAME test_arm_gravity COMMAND test_arm_gravity
    ${CMAKE_CURRENT_SOURCE_DIR}/config/g1_arm_model.json)
  set(dfq_reference_urdf "${CMAKE_CURRENT_SOURCE_DIR}/../../../../.runtime/unitree-arm-ik/models/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf")
  if(EXISTS "${dfq_reference_urdf}")
    add_test(NAME test_arm_gravity_dfq_reference COMMAND test_arm_gravity
      ${CMAKE_CURRENT_SOURCE_DIR}/config/g1_arm_model.json "${dfq_reference_urdf}")
  endif()
  add_executable(test_arm_outlet_core test/test_arm_outlet_core.cpp)
  target_compile_features(test_arm_outlet_core PRIVATE cxx_std_17)
  target_compile_options(test_arm_outlet_core PRIVATE -UNDEBUG)
  target_include_directories(test_arm_outlet_core PRIVATE include)
  target_link_libraries(test_arm_outlet_core jsoncpp_lib)
  add_test(NAME test_arm_outlet_core COMMAND test_arm_outlet_core
    ${CMAKE_CURRENT_SOURCE_DIR}/config/g1_arm_model.json)
  add_test(NAME test_arm_pelvis_and_gravity_control COMMAND test_arm_outlet_core
    ${CMAKE_CURRENT_SOURCE_DIR}/config/g1_arm_model.json --pelvis-and-gravity-only)
  add_test(NAME test_arm_measured_completion COMMAND test_arm_outlet_core
    ${CMAKE_CURRENT_SOURCE_DIR}/config/g1_arm_model.json --completion-only)
  add_executable(test_arm_sdk_startup test/test_arm_sdk_startup.cpp)
  target_compile_features(test_arm_sdk_startup PRIVATE cxx_std_17)
  target_compile_options(test_arm_sdk_startup PRIVATE -UNDEBUG)
  target_include_directories(test_arm_sdk_startup PRIVATE include)
  add_test(NAME test_arm_sdk_startup COMMAND test_arm_sdk_startup)
  # The arm outlet's core and protocol with a simulated robot, for tests of the tool layer.
  add_executable(g1_arm_outlet_sim test/g1_arm_outlet_sim.cpp)
  target_compile_features(g1_arm_outlet_sim PRIVATE cxx_std_17)
  target_include_directories(g1_arm_outlet_sim PRIVATE include)
  target_link_libraries(g1_arm_outlet_sim jsoncpp_lib Threads::Threads)
  add_executable(test_waypoint_queue test/test_waypoint_queue.cpp)
  target_compile_features(test_waypoint_queue PRIVATE cxx_std_17)
  target_include_directories(test_waypoint_queue PRIVATE include)
  ament_target_dependencies(test_waypoint_queue plan_interfaces)
  add_test(NAME test_waypoint_queue COMMAND test_waypoint_queue)
  add_executable(test_codex_queue test/test_codex_queue.cpp)
  target_compile_features(test_codex_queue PRIVATE cxx_std_17)
  target_compile_options(test_codex_queue PRIVATE -UNDEBUG)
  target_include_directories(test_codex_queue PRIVATE include)
  ament_target_dependencies(test_codex_queue geometry_msgs plan_interfaces rclcpp std_msgs std_srvs)
  target_link_libraries(test_codex_queue jsoncpp_lib)
  add_test(NAME test_codex_queue COMMAND test_codex_queue)
  add_executable(test_manual_step_core test/test_manual_step_core.cpp)
  target_compile_features(test_manual_step_core PRIVATE cxx_std_17)
  target_compile_options(test_manual_step_core PRIVATE -UNDEBUG)
  target_include_directories(test_manual_step_core PRIVATE include)
  target_link_libraries(test_manual_step_core jsoncpp_lib)
  add_test(NAME test_manual_step_core COMMAND test_manual_step_core)
  add_executable(test_sonic_motion test/test_sonic_motion.cpp)
  target_compile_features(test_sonic_motion PRIVATE cxx_std_17)
  target_compile_options(test_sonic_motion PRIVATE -UNDEBUG)
  target_include_directories(test_sonic_motion PRIVATE include)
  target_link_libraries(test_sonic_motion jsoncpp_lib)
  add_test(NAME test_sonic_motion COMMAND test_sonic_motion)
  add_executable(test_queue_store test/test_queue_store.cpp)
  target_compile_features(test_queue_store PRIVATE cxx_std_17)
  target_compile_options(test_queue_store PRIVATE -UNDEBUG)
  target_include_directories(test_queue_store PRIVATE include)
  target_link_libraries(test_queue_store jsoncpp_lib)
  add_test(NAME test_queue_store COMMAND test_queue_store)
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
