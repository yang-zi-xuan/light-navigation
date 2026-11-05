cmake_minimum_required(VERSION 3.5)

project(gcopter)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_CXX_FLAGS "-std=c++14")
# set(CMAKE_BUILD_TYPE "Release")
# set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")
set(CMAKE_CXX_FLAGS "-O3 -Werror")

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find_package(Eigen3 REQUIRED)
# find_package(PCL REQUIRED)

# find_package(catkin REQUIRED COMPONENTS
#   roscpp
#   std_msgs
#   geometry_msgs
#   sensor_msgs
#   visualization_msgs
# find_package(fastcdr)
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
include_directories(${PCL_INCLUDE_DIRS})
find_package(OpenCV REQUIRED)
find_package(TBB REQUIRED)

file(GLOB_RECURSE GCOPTER_SRCS "src/gcopter/*.cpp")

# ament_auto_add_library(${PROJECT_NAME} SHARED
#   DIRECTORY src/gcopter
# )

ament_auto_add_executable(global_planning 
  src/global_planning.cpp
  ${GCOPTER_SRCS})

# Ensure Eigen include directory is added
include_directories(${EIGEN3_INCLUDE_DIRS})
include_directories(${OpenCV_INCLUDE_DIRS})
target_link_libraries(global_planning ${OpenCV_LIBS} ${PCL_LIBRARIES} TBB::tbb)

ament_auto_add_executable(se2_planner src/se2_planner_node.cpp)
ament_auto_add_executable(dynamic_obstacle_tracker src/dynamic_obstacle_tracker_node.cpp)
find_package(Threads REQUIRED)
target_link_libraries(se2_planner Threads::Threads)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME planner_observation_recovery COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_observation_recovery.py $<TARGET_FILE:global_planning>)
  set_tests_properties(planner_observation_recovery PROPERTIES TIMEOUT 75
    ENVIRONMENT "ROS_DOMAIN_ID=192;ROS_LOCALHOST_ONLY=1")
  add_executable(test_dynamic_obstacle_tracker test/test_dynamic_obstacle_tracker.cpp)
  target_include_directories(test_dynamic_obstacle_tracker PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  add_test(NAME dynamic_obstacle_tracker_core COMMAND test_dynamic_obstacle_tracker)
  add_executable(test_se2_planner test/test_se2_planner.cpp)
  target_include_directories(test_se2_planner PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  add_test(NAME se2_planner_core COMMAND test_se2_planner)
  add_executable(test_se2_planner_controller test/test_se2_planner_controller.cpp)
  target_include_directories(test_se2_planner_controller PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../mpc_tracking/include)
  add_test(NAME se2_planner_controller_core COMMAND test_se2_planner_controller
    ${CMAKE_CURRENT_SOURCE_DIR}/../g1_navigation_bringup/config/se2_navigation.yaml)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_trajectory_coverage test/test_trajectory_coverage.cpp)
  target_include_directories(test_trajectory_coverage PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include ${EIGEN3_INCLUDE_DIRS})
  ament_target_dependencies(test_trajectory_coverage rclcpp sdf_interfaces)
  target_link_libraries(test_trajectory_coverage TBB::tbb)

  ament_add_gtest(test_endpoint_optimizer
    test/test_endpoint_optimizer.cpp
    src/gcopter/endpoint_optimizer.cpp
    src/gcopter/jps_search.cpp
    src/gcopter/directional_access_map.cpp)
  target_include_directories(test_endpoint_optimizer PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${EIGEN3_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS})
  ament_target_dependencies(test_endpoint_optimizer
    rclcpp
    sdf_interfaces)
  target_link_libraries(test_endpoint_optimizer ${OpenCV_LIBS} TBB::tbb)
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
  install(DIRECTORY config
    DESTINATION share/${PROJECT_NAME}
  )
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../config")
  install(DIRECTORY ../config/
    DESTINATION share/${PROJECT_NAME}/config
  )
endif()

ament_auto_package()
