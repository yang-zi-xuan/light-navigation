cmake_minimum_required(VERSION 3.8)
project(map_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "-O3 -Werror -Wall -Wextra")

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


# 查找依赖包
find_package(ament_cmake_auto REQUIRED)
find_package(TBB REQUIRED)
ament_auto_find_build_dependencies()
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
include_directories(${PCL_INCLUDE_DIRS})

# 检查ROS_DISTRO环境变量
if(DEFINED ENV{ROS_DISTRO})
  set(ROS_DISTRO $ENV{ROS_DISTRO})
  message(STATUS "Detected ROS distro: ${ROS_DISTRO}")
  
  if(ROS_DISTRO STREQUAL "jazzy")
    add_definitions(-DROS2_JAZZY)
    message(STATUS "Building for ROS2 Jazzy")
  elseif(ROS_DISTRO STREQUAL "humble")
    add_definitions(-DROS2_HUMBLE)
    message(STATUS "Building for ROS2 Humble")
  endif()
  
else()
  message(WARNING "ROS_DISTRO environment variable not set")
endif()


###########
## Build ##
###########


ament_auto_add_library(${PROJECT_NAME} SHARED
  src/bridge_node.cpp
  src/ground_filter_node.cpp
)

ament_target_dependencies(${PROJECT_NAME}
  sdf_interfaces
)

target_link_libraries(${PROJECT_NAME}
  TBB::tbb
  ${PCL_LIBRARIES}
)

include_directories(
  include
)

# test_node 
# ament_auto_add_executable( test_node
#     src/main.cpp
# )

# Component
rclcpp_components_register_nodes(${PROJECT_NAME}
  PLUGIN Component_Map_Bridge
  # EXECUTABLE ${PROJECT_NAME}_node
)
rclcpp_components_register_nodes(${PROJECT_NAME}
  PLUGIN Component_Ground_Filter
)

# # Export runtime dependency for generated messages
# ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_static_obstacle_history test/test_static_obstacle_history.cpp)
  target_include_directories(test_static_obstacle_history PRIVATE include)
  add_test(NAME g1_static_obstacle_history COMMAND test_static_obstacle_history)
  add_executable(test_history_capacity test/test_history_capacity.cpp)
  target_include_directories(test_history_capacity PRIVATE include)
  add_test(NAME g1_history_capacity COMMAND test_history_capacity)
  ament_auto_add_executable(test_history_fusion test/test_history_fusion.cpp)
  target_link_libraries(test_history_fusion ${PROJECT_NAME} ${PCL_LIBRARIES})
  add_test(NAME g1_history_fusion COMMAND test_history_fusion)
  set_tests_properties(g1_history_fusion PROPERTIES
    TIMEOUT 60 ENVIRONMENT "ROS_DOMAIN_ID=188;ROS_LOCALHOST_ONLY=1")
  add_executable(test_height_projection test/test_height_projection.cpp)
  target_include_directories(test_height_projection PRIVATE include)
  add_test(NAME g1_height_projection COMMAND test_height_projection)
  ament_auto_add_executable(test_odometry_callback test/test_odometry_callback.cpp)
  target_link_libraries(test_odometry_callback ${PROJECT_NAME} ${PCL_LIBRARIES})
  add_test(NAME g1_odometry_callback COMMAND test_odometry_callback)
  set_tests_properties(g1_odometry_callback PROPERTIES
    TIMEOUT 20 ENVIRONMENT "ROS_DOMAIN_ID=186;ROS_LOCALHOST_ONLY=1")
  ament_auto_add_executable(test_observation_timing test/test_observation_timing.cpp)
  target_link_libraries(test_observation_timing ${PROJECT_NAME} ${PCL_LIBRARIES})
  add_test(NAME g1_observation_timing COMMAND test_observation_timing)
  set_tests_properties(g1_observation_timing PROPERTIES
    TIMEOUT 20 ENVIRONMENT "ROS_DOMAIN_ID=186;ROS_LOCALHOST_ONLY=1")
  ament_auto_add_executable(test_rolling_map test/test_rolling_map.cpp)
  target_link_libraries(test_rolling_map ${PROJECT_NAME} ${PCL_LIBRARIES})
  add_test(NAME g1_rolling_map COMMAND test_rolling_map)
  set_tests_properties(g1_rolling_map PROPERTIES
    TIMEOUT 20 ENVIRONMENT "ROS_DOMAIN_ID=187;ROS_LOCALHOST_ONLY=1")
  add_executable(test_ground_segmentation test/test_ground_segmentation.cpp)
  target_include_directories(test_ground_segmentation PRIVATE include)
  add_test(NAME g1_ground_segmentation COMMAND test_ground_segmentation)
  ament_auto_add_executable(test_ground_filter_node test/test_ground_filter_node.cpp)
  target_link_libraries(test_ground_filter_node ${PROJECT_NAME} ${PCL_LIBRARIES})
  add_test(NAME g1_ground_filter_node COMMAND test_ground_filter_node)
  set_tests_properties(g1_ground_filter_node PROPERTIES
    TIMEOUT 60 ENVIRONMENT "ROS_DOMAIN_ID=189;ROS_LOCALHOST_ONLY=1")
endif()

ament_auto_package()
