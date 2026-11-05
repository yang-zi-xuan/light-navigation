cmake_minimum_required(VERSION 3.5)
project(sensor_hub_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BufferedSample.msg"
  "msg/SystemCommand.msg"
  "msg/SystemObservation.msg"
  "msg/Pocket3State.msg"
  "srv/GetBuffer.srv"
  "srv/SetPocket3Control.srv"
  DEPENDENCIES std_msgs
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
