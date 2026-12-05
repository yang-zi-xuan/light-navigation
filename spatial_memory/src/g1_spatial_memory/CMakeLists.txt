cmake_minimum_required(VERSION 3.8)
project(g1_spatial_memory)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(unitree_hg REQUIRED)
find_package(Threads REQUIRED)

add_library(g1_joint_reader SHARED src/joint_reader.cpp)
ament_target_dependencies(g1_joint_reader rclcpp unitree_hg)
target_link_libraries(g1_joint_reader Threads::Threads)
install(TARGETS g1_joint_reader LIBRARY DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/g1_body_model.py DESTINATION lib/${PROJECT_NAME} RENAME g1_body_model)
install(FILES scripts/body_kinematics.py scripts/dfq_feedback.py scripts/dfq_serial.py scripts/joint_feedback_input.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES BODY_MODEL.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  foreach(test test_body test_dfq_serial test_joint_feedback_input)
    add_test(NAME ${test} COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/${test}.py)
  endforeach()
  add_executable(test_joint_source_tracking test/test_joint_source_tracking.cpp)
  target_compile_options(test_joint_source_tracking PRIVATE -UNDEBUG)
  add_test(NAME test_joint_source_tracking COMMAND $<TARGET_FILE:test_joint_source_tracking>)
endif()
ament_package()
