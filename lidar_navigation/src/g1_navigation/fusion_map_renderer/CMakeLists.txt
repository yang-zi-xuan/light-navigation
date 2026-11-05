cmake_minimum_required(VERSION 3.5)
project(fusion_map_renderer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  # Python evaluates a*b+c without fusing; keep pixel rounding identical to the reference.
  add_compile_options(-ffp-contract=off)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sdf_interfaces REQUIRED)
find_package(ZLIB REQUIRED)

# ROS-free rasteriser shared by the node, the offline CLI and the tests.
add_library(fusion_map_render STATIC src/render.cpp src/inputs.cpp)
target_include_directories(fusion_map_render PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
target_link_libraries(fusion_map_render PUBLIC ZLIB::ZLIB)
set_target_properties(fusion_map_render PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(fusion_map_renderer src/renderer_node.cpp)
target_link_libraries(fusion_map_renderer fusion_map_render)
ament_target_dependencies(fusion_map_renderer rclcpp nav_msgs sensor_msgs std_msgs sdf_interfaces)

add_executable(render_cli src/render_cli.cpp)
target_link_libraries(render_cli fusion_map_render)

install(TARGETS fusion_map_renderer render_cli DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_json_and_render test/test_json_and_render.cpp)
  target_link_libraries(test_json_and_render fusion_map_render)
endif()

ament_package()
