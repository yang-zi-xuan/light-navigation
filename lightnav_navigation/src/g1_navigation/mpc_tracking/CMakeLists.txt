cmake_minimum_required(VERSION 3.8)
project(mpc_tracking)

find_package(ament_cmake REQUIRED)
set(ROS_DEPENDENCIES rclcpp geometry_msgs nav_msgs visualization_msgs std_msgs plan_interfaces)
foreach(dependency IN LISTS ROS_DEPENDENCIES)
  find_package(${dependency} REQUIRED)
endforeach()

add_executable(forward_path_tracking src/forward_path_tracking_node.cpp)
target_compile_features(forward_path_tracking PRIVATE cxx_std_17)
target_compile_options(forward_path_tracking PRIVATE -O3)
target_include_directories(forward_path_tracking PRIVATE include)
ament_target_dependencies(forward_path_tracking ${ROS_DEPENDENCIES})

if(BUILD_TESTING)
  enable_testing()

  add_executable(test_lightnav_tracking test/test_lightnav_tracking.cpp)
  target_compile_features(test_lightnav_tracking PRIVATE cxx_std_17)
  target_include_directories(test_lightnav_tracking PRIVATE include)
  ament_target_dependencies(test_lightnav_tracking ${ROS_DEPENDENCIES})
  add_test(NAME g1_lightnav_tracking COMMAND test_lightnav_tracking)
  set_tests_properties(g1_lightnav_tracking PROPERTIES
    TIMEOUT 20 ENVIRONMENT "ROS_DOMAIN_ID=185;ROS_LOCALHOST_ONLY=1")

  add_executable(test_forward_tracker test/test_forward_tracker.cpp)
  target_compile_features(test_forward_tracker PRIVATE cxx_std_17)
  target_compile_options(test_forward_tracker PRIVATE -UNDEBUG)
  target_include_directories(test_forward_tracker PRIVATE include)
  add_test(NAME g1_forward_tracker COMMAND test_forward_tracker)

endif()

install(TARGETS forward_path_tracking DESTINATION lib/${PROJECT_NAME})
ament_package()
