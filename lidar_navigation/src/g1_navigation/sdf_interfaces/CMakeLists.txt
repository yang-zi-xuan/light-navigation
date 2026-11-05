cmake_minimum_required(VERSION 3.8)
project(sdf_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SdfMap.msg"
  "msg/SdfObservation.msg"
  "msg/Vec2i.msg"
  "msg/Vec2d.msg"
  
  DEPENDENCIES
    std_msgs
)

ament_package()
