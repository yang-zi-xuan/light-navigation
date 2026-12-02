cmake_minimum_required(VERSION 3.16)
project(sonic_planner_g1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(ONNXRUNTIME_ROOT "" CACHE PATH "ONNX Runtime C++ distribution")
find_path(ORT_INCLUDE onnxruntime_cxx_api.h HINTS "${ONNXRUNTIME_ROOT}/include" REQUIRED)
find_library(ORT_LIBRARY onnxruntime HINTS "${ONNXRUNTIME_ROOT}/lib" REQUIRED)
set(MUJOCO_ROOT "" CACHE PATH "MuJoCo package directory")
find_path(MUJOCO_INCLUDE mujoco/mujoco.h HINTS "${MUJOCO_ROOT}/include" REQUIRED)
find_library(MUJOCO_LIBRARY mujoco HINTS "${MUJOCO_ROOT}" "${MUJOCO_ROOT}/lib")
if(NOT MUJOCO_LIBRARY AND MUJOCO_ROOT)
  file(GLOB MUJOCO_LIBS "${MUJOCO_ROOT}/libmujoco.so.*")
  if(MUJOCO_LIBS)
    list(GET MUJOCO_LIBS 0 MUJOCO_LIBRARY)
  endif()
endif()
if(NOT MUJOCO_LIBRARY)
  message(FATAL_ERROR "Set MUJOCO_ROOT to the installed MuJoCo package")
endif()
find_path(JSON_INCLUDE nlohmann/json.hpp REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)
# SDK2 on older JetPack images may be installed as headers/libraries without a
# CMake package. Keep that layout compatible with the G1 navigation bridge.
set(UNITREE_SDK2_ROOT "" CACHE PATH "Existing Unitree SDK2 installation")
find_package(unitree_sdk2 QUIET CONFIG)
if(NOT TARGET unitree_sdk2)
  find_path(SONIC_UNITREE_INCLUDE unitree/robot/channel/channel_publisher.hpp
    HINTS "${UNITREE_SDK2_ROOT}/include" REQUIRED)
  find_library(SONIC_UNITREE_LIBRARY unitree_sdk2
    HINTS "${UNITREE_SDK2_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}" "${UNITREE_SDK2_ROOT}/lib" REQUIRED)
  find_path(SONIC_DDS_INCLUDE dds/dds.h REQUIRED)
  find_path(SONIC_DDSCXX_INCLUDE dds/dds.hpp PATH_SUFFIXES ddscxx REQUIRED)
  find_library(SONIC_DDS_LIBRARY ddsc REQUIRED)
  find_library(SONIC_DDSCXX_LIBRARY ddscxx REQUIRED)
  add_library(unitree_sdk2 INTERFACE)
  target_include_directories(unitree_sdk2 INTERFACE
    "${SONIC_UNITREE_INCLUDE}" "${SONIC_DDS_INCLUDE}" "${SONIC_DDSCXX_INCLUDE}")
  target_link_libraries(unitree_sdk2 INTERFACE
    "${SONIC_UNITREE_LIBRARY}" "${SONIC_DDSCXX_LIBRARY}" "${SONIC_DDS_LIBRARY}")
endif()
add_library(sonic_runtime
  src/robomimic/inference.cpp src/robomimic/sonic.cpp
  src/robomimic/planner.cpp src/robomimic/tensorrt.cpp src/robomimic/control_socket.cpp)
target_include_directories(sonic_runtime PUBLIC include "${JSON_INCLUDE}" "${MUJOCO_INCLUDE}" PRIVATE "${ORT_INCLUDE}")
target_link_libraries(sonic_runtime PUBLIC Eigen3::Eigen Threads::Threads "${MUJOCO_LIBRARY}"
  PRIVATE OpenSSL::Crypto "${ORT_LIBRARY}")
target_compile_options(sonic_runtime PRIVATE -Wall -Wextra -Wno-deprecated-declarations)

option(RM_TENSORRT "Compile the optional TensorRT 8 backend" OFF)
if(RM_TENSORRT)
  find_path(TRT_INCLUDE NvInfer.h HINTS /usr/include/aarch64-linux-gnu /usr/include/x86_64-linux-gnu REQUIRED)
  find_path(CUDA_INCLUDE cuda_runtime_api.h HINTS /usr/local/cuda/include REQUIRED)
  find_library(TRT_LIBRARY nvinfer REQUIRED)
  find_library(CUDART_LIBRARY cudart HINTS /usr/local/cuda/lib64 REQUIRED)
  target_compile_definitions(sonic_runtime PRIVATE RM_TENSORRT)
  target_include_directories(sonic_runtime PRIVATE "${TRT_INCLUDE}" "${CUDA_INCLUDE}")
  target_link_libraries(sonic_runtime PRIVATE "${TRT_LIBRARY}" "${CUDART_LIBRARY}")
  add_executable(planner_engine_check src/robomimic/planner_engine_check.cpp)
  target_link_libraries(planner_engine_check PRIVATE sonic_runtime)
endif()

add_executable(sonic_planner src/main.cpp src/interface/IOSDK.cpp src/interface/publication_guard.cpp)
target_sources(sonic_planner PRIVATE src/robomimic/shadow_physics.cpp)
target_link_libraries(sonic_planner PRIVATE sonic_runtime unitree_sdk2)
find_path(G1_ARM_INCLUDE navigation_bridge/arm_kinematics.hpp
  HINTS "${CMAKE_CURRENT_SOURCE_DIR}/../lidar_navigation/src/g1_navigation/navigation_bridge/include" REQUIRED)
find_path(ARM_JSON_INCLUDE json/json.h PATH_SUFFIXES jsoncpp REQUIRED)
find_library(ARM_JSON_LIBRARY jsoncpp REQUIRED)
target_sources(sonic_planner PRIVATE src/robomimic/standing_arm.cpp)
target_include_directories(sonic_planner PRIVATE "${G1_ARM_INCLUDE}" "${ARM_JSON_INCLUDE}")
target_link_libraries(sonic_planner PRIVATE "${ARM_JSON_LIBRARY}")
enable_testing()
add_executable(test_publication_guard tests/test_publication_guard.cpp src/interface/publication_guard.cpp)
target_include_directories(test_publication_guard PRIVATE include)
target_link_libraries(test_publication_guard PRIVATE unitree_sdk2 Threads::Threads)
foreach(scenario present late)
  add_test(NAME publication_guard_${scenario} COMMAND test_publication_guard ${scenario})
  set_tests_properties(publication_guard_${scenario} PROPERTIES TIMEOUT 20 RUN_SERIAL TRUE)
endforeach()
add_test(NAME offline_startup COMMAND sonic_planner --check-only --config-dir "${CMAKE_CURRENT_SOURCE_DIR}/config")
add_executable(test_motion_handoff tests/test_motion_handoff.cpp)
target_include_directories(test_motion_handoff PRIVATE include)
target_link_libraries(test_motion_handoff PRIVATE Threads::Threads)
add_test(NAME motion_handoff COMMAND test_motion_handoff)
find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  add_test(NAME startup_model_self_check_options
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_startup_options.py"
            "$<TARGET_FILE:sonic_planner>" "${CMAKE_CURRENT_SOURCE_DIR}/config"
            "${G1_ARM_INCLUDE}/../config/g1_arm_model.json")
  set_tests_properties(startup_model_self_check_options PROPERTIES TIMEOUT 60)
  add_test(NAME shadow_control_socket
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_shadow_control.py"
            "$<TARGET_FILE:sonic_planner>" "${CMAKE_CURRENT_SOURCE_DIR}/config")
  set_tests_properties(shadow_control_socket PROPERTIES TIMEOUT 60)
endif()
add_executable(test_standing_arm tests/test_standing_arm.cpp src/robomimic/standing_arm.cpp)
target_include_directories(test_standing_arm PRIVATE "${G1_ARM_INCLUDE}" "${ARM_JSON_INCLUDE}")
target_link_libraries(test_standing_arm PRIVATE sonic_runtime "${ARM_JSON_LIBRARY}")
add_test(NAME standing_arm_limits COMMAND test_standing_arm "${CMAKE_CURRENT_SOURCE_DIR}/config"
  "${G1_ARM_INCLUDE}/../config/g1_arm_model.json")
set_tests_properties(standing_arm_limits PROPERTIES TIMEOUT 15)
add_test(NAME standing_arm_preflight COMMAND sonic_planner --check-hardware-gate
  --config-dir "${CMAKE_CURRENT_SOURCE_DIR}/config"
  --arm-geometry "${G1_ARM_INCLUDE}/../config/g1_arm_model.json" --end-effector inspire_dfq)
set_tests_properties(standing_arm_preflight PROPERTIES PASS_REGULAR_EXPRESSION "built-in defaults")
