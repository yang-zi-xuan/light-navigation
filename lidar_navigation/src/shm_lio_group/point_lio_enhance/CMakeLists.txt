cmake_minimum_required(VERSION 3.8)
project(point_lio_enhance)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# add_compile_options(-Wall -Wextra -Werror=unused-variable -Werror=unused-function -O3)
add_compile_options(-Werror=unused-function -O3)

# add_compile_options(-Werror=unused-function -O3 -march=native -flto=auto -funroll-loops)
# set(CMAKE_INTERPROCEDURAL_OPTIMIZATION TRUE

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

# set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14 -pthread -std=c++0x -std=c++14 -fexceptions")
# set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)" )
  include(ProcessorCount)
  ProcessorCount(N)
  if(N GREATER 5)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=4)
  elseif(N GREATER 3)
    math(EXPR PROC_NUM "${N} - 2")
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM="${PROC_NUM}")
  else()
    add_definitions(-DMP_PROC_NUM=1)
  endif()
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

# Find packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LioInfo.msg"
  "msg/LioState.msg"
  DEPENDENCIES
    std_msgs
)

find_package(Eigen3 REQUIRED)


# OpenMP
find_package(OpenMP QUIET)
if(OPENMP_FOUND)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
endif()

find_package(TBB REQUIRED)
find_package(Threads REQUIRED)

include_directories(
        include
        ${EIGEN3_INCLUDE_DIR}
        ${PCL_INCLUDE_DIRS}
)

link_directories(
	include
	${PCL_LIBRARY_DIRS}
)

# Declare a ROS2 executable
add_executable(point_lio_enhance_node src/laserMapping.cpp
                src/li_initialization.cpp src/parameters.cpp src/preprocess.cpp src/Estimator.cpp 
                src/IMU_Processing.cpp src/ros_output.cpp
                src/pointcloud_input.cpp src/sensor_input.cpp src/time_alignment.cpp)
if("$ENV{ROS_DISTRO}" STREQUAL "foxy")
  target_compile_definitions(point_lio_enhance_node PRIVATE G1_ROS_FOXY)
endif()

if(COMMAND rosidl_get_typesupport_target)
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
  target_link_libraries(point_lio_enhance_node ${cpp_typesupport_target})
else()
  rosidl_target_interfaces(point_lio_enhance_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
endif()

ament_target_dependencies(point_lio_enhance_node
  rclcpp
  rclpy
  geometry_msgs
  nav_msgs
  sensor_msgs
  diagnostic_msgs
  visualization_msgs

  pcl_conversions
  tf2_ros
  tf2_geometry_msgs
  std_msgs
  std_srvs
)

target_link_libraries(point_lio_enhance_node ${PCL_LIBRARIES})
target_link_libraries(point_lio_enhance_node TBB::tbb Threads::Threads)

# Install the executable
install(TARGETS
        point_lio_enhance_node
        DESTINATION lib/${PROJECT_NAME}
)

install(
        DIRECTORY config launch rviz_cfg
        DESTINATION share/${PROJECT_NAME}
)

# Export dependencies
# ament_export_dependencies(rclcpp rclpy geometry_msgs nav_msgs sensor_msgs pcl_conversions tf2_ros livox_ros_driver2 Eigen3 PCL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion_recovery test/test_motion_recovery.cpp)
  ament_add_gtest(test_lidar_observability test/test_lidar_observability.cpp)
  ament_add_gtest(test_lidar_correction test/test_lidar_correction.cpp)
  ament_add_gtest(test_plane_geometry test/test_plane_geometry.cpp)
  ament_add_gtest(test_sensor_time_alignment
    test/test_sensor_time_alignment.cpp src/time_alignment.cpp)
  ament_add_gtest(test_sensor_imu_conversion test/test_sensor_imu_conversion.cpp)
  ament_target_dependencies(test_sensor_imu_conversion sensor_msgs)
  ament_add_gtest(test_sensor_input
    test/test_sensor_input.cpp src/sensor_input.cpp src/time_alignment.cpp
    TIMEOUT 20
    ENV ROS_DOMAIN_ID=194 ROS_LOCALHOST_ONLY=1)
  ament_target_dependencies(test_sensor_input rclcpp sensor_msgs diagnostic_msgs)
  target_link_libraries(test_sensor_input Threads::Threads)
  ament_add_gtest(test_imu_initialization
    test/test_imu_initialization.cpp
    src/IMU_Processing.cpp
  )
  ament_target_dependencies(test_imu_initialization
    rclcpp geometry_msgs nav_msgs sensor_msgs pcl_conversions tf2_ros tf2_geometry_msgs
  )
  target_link_libraries(test_imu_initialization ${PCL_LIBRARIES})

  ament_add_gtest(test_ros_output_retention
    test/test_ros_output_retention.cpp
    src/ros_output.cpp
    TIMEOUT 30
    ENV ROS_LOCALHOST_ONLY=1
  )
  ament_target_dependencies(test_ros_output_retention
    rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs
   pcl_conversions tf2_ros tf2_geometry_msgs
  )
  target_link_libraries(test_ros_output_retention
    ${cpp_typesupport_target} ${PCL_LIBRARIES} TBB::tbb
  )
  if(NOT COMMAND rosidl_get_typesupport_target)
    rosidl_target_interfaces(test_ros_output_retention ${PROJECT_NAME} "rosidl_typesupport_cpp")
  endif()
  ament_add_gtest(test_g1_initialization
    test/test_g1_initialization.cpp src/pointcloud_input.cpp
    src/IMU_Processing.cpp)
  ament_target_dependencies(test_g1_initialization
    rclcpp geometry_msgs nav_msgs sensor_msgs pcl_conversions tf2_ros)
  target_link_libraries(test_g1_initialization ${PCL_LIBRARIES})

  ament_add_gtest(test_sensor_sync
    test/test_sensor_sync.cpp src/li_initialization.cpp
    src/preprocess.cpp src/pointcloud_input.cpp)
  ament_target_dependencies(test_sensor_sync
    rclcpp geometry_msgs nav_msgs sensor_msgs pcl_conversions tf2_ros)
  target_link_libraries(test_sensor_sync ${PCL_LIBRARIES} TBB::tbb)
endif()

ament_package()
