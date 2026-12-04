cmake_minimum_required(VERSION 3.8)
project(plan_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/NavigationGoal.msg"
  "msg/NavigationControl.msg"
  "msg/NavigationEvent.msg"
  "srv/SubmitNavigationGoal.srv"
  "srv/QueryNavigationGoal.srv"
  "srv/CancelNavigationGoal.srv"
  "srv/CancelLightNavTracking.srv"
  "msg/MincoTrajectory.msg"
  "msg/NavigationWaypoint.msg"
  "msg/NavigationProgress.msg"
  "msg/NavigationSegmentPreview.msg"
  "msg/NavigationQueueState.msg"
  "srv/ManageWaypointQueue.srv"
  "srv/ManageFusionWaypointQueue.srv"
  "srv/PreviewNavigationSegment.srv"
  "msg/CmdVelOri.msg"
  "msg/RelativeGoal.msg"
  "msg/RelativeGoalResult.msg"
  "msg/Se2Path.msg"
  "msg/DynamicObstacle.msg"
  "msg/DynamicObstacleArray.msg"
  "msg/ManualSegment.msg"
  "msg/ManualStep.msg"
  "srv/ManualStep.srv"

  DEPENDENCIES
    std_msgs
    geometry_msgs
    builtin_interfaces
)

add_library(navigation_identity INTERFACE)
target_include_directories(navigation_identity INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(TARGETS navigation_identity EXPORT navigation_identityTargets)
ament_export_targets(navigation_identityTargets)
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)

ament_package()
