cmake_minimum_required(VERSION 3.8)
project(rog_map)

cmake_policy(SET CMP0069 NEW)  # Required for CheckIPOSupported (LTO)
# Jetson 的 CMake 3.22 不提供此策略；支持时采用新版 ROOT 变量查找行为。
if(POLICY CMP0144)
    cmake_policy(SET CMP0144 NEW)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")
add_definitions(-DORIGIN_AT_CENTER)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)
# set(CMAKE_CXX_FLAGS "-Wall")

# set(USER_OPTIMIZATION_LEVEL "-O3")
# set(USER_Optimize_DIR "src/*/")
# file(GLOB_RECURSE USER_SRC_FILES ${USER_Optimize_DIR}/*.cpp ${USER_Optimize_DIR}/*.c)
# set_source_files_properties(
#         ${USER_SRC_FILES}
#         PROPERTIES COMPILE_FLAGS ${USER_OPTIMIZATION_LEVEL}
# )

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 查找依赖包
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
find_package(TBB REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)
target_link_libraries(${PROJECT_NAME} ${PCL_LIBRARIES} TBB::tbb)
# 组件由 dlopen 加载，缺失符号必须在链接阶段发现。
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set_property(TARGET ${PROJECT_NAME} APPEND_STRING PROPERTY LINK_FLAGS " -Wl,--no-undefined")
endif()

# Optimization flags applied directly to the target
target_compile_options(${PROJECT_NAME} PRIVATE
    -O3                # Aggressive optimization
    -march=native      # Use CPU-specific SIMD instructions (AVX2/SSE4.2 etc.)
    -ffast-math        # Relax floating-point precision for performance
    -funroll-loops     # Unroll small loops
)

# Enable LTO (Link-Time Optimization) for cross-TU inlining
include(CheckIPOSupported)
check_ipo_supported(RESULT lto_supported OUTPUT lto_error)
if(lto_supported)
    set_property(TARGET ${PROJECT_NAME} PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
    message(STATUS "[rog_map] LTO enabled")
else()
    message(WARNING "[rog_map] LTO not supported: ${lto_error}")
endif()

# Add optimization info flag
# target_compile_options(${PROJECT_NAME} PRIVATE -fopt-info-inline-optimized)

# Disable runtime checks for Eigen and standard asserts
target_compile_definitions(${PROJECT_NAME} PRIVATE
    EIGEN_NO_DEBUG           # Disable Eigen assertion checks
    NDEBUG                   # Disable standard assert()
    EIGEN_DONT_PARALLELIZE   # Avoid Eigen internal OpenMP conflicting with TBB
)

# Component
rclcpp_components_register_nodes(${PROJECT_NAME}
  PLUGIN rog_map::Component_ROGMap
  EXECUTABLE ${PROJECT_NAME}_node
)

if(BUILD_TESTING)
    enable_testing()
    ament_auto_add_executable(test_latest_cloud test/test_latest_cloud.cpp)
    target_link_libraries(test_latest_cloud ${PROJECT_NAME} ${PCL_LIBRARIES})
    # ROGMap embeds Eigen-aligned members. Match the library target's Eigen ABI.
    target_compile_options(test_latest_cloud PRIVATE -march=native)
    target_compile_definitions(test_latest_cloud PRIVATE
        EIGEN_NO_DEBUG NDEBUG EIGEN_DONT_PARALLELIZE)
    add_test(NAME g1_parallel_rays_full COMMAND test_latest_cloud --rays-full)
    set_tests_properties(g1_parallel_rays_full PROPERTIES
        TIMEOUT 30 ENVIRONMENT "ROS_DOMAIN_ID=183;ROS_LOCALHOST_ONLY=1")
    add_test(NAME g1_parallel_rays COMMAND test_latest_cloud --rays)
    set_tests_properties(g1_parallel_rays PROPERTIES
        TIMEOUT 30 ENVIRONMENT "ROS_DOMAIN_ID=184;ROS_LOCALHOST_ONLY=1")
    add_test(NAME g1_latest_cloud COMMAND test_latest_cloud)
    set_tests_properties(g1_latest_cloud PROPERTIES
        TIMEOUT 20 ENVIRONMENT "ROS_DOMAIN_ID=186;ROS_LOCALHOST_ONLY=1")
    add_test(NAME g1_latest_cloud_batch COMMAND test_latest_cloud --batch)
    set_tests_properties(g1_latest_cloud_batch PROPERTIES
        TIMEOUT 20 ENVIRONMENT "ROS_DOMAIN_ID=187;ROS_LOCALHOST_ONLY=1")
    add_test(NAME g1_contended_occ_export COMMAND test_latest_cloud --viz)
    set_tests_properties(g1_contended_occ_export PROPERTIES
        TIMEOUT 20 ENVIRONMENT "ROS_DOMAIN_ID=188;ROS_LOCALHOST_ONLY=1")
    add_test(NAME g1_fading_11_updates COMMAND test_latest_cloud --fading)
    add_test(NAME g1_fading_101_updates COMMAND test_latest_cloud --fading-old)
    set_tests_properties(g1_fading_11_updates g1_fading_101_updates PROPERTIES
        TIMEOUT 20 ENVIRONMENT "ROS_DOMAIN_ID=189;ROS_LOCALHOST_ONLY=1")
    ament_auto_add_executable(test_ray_evidence test/test_ray_evidence.cpp)
    target_link_libraries(test_ray_evidence ${PROJECT_NAME} ${PCL_LIBRARIES})
    target_compile_options(test_ray_evidence PRIVATE -march=native)
    target_compile_definitions(test_ray_evidence PRIVATE EIGEN_NO_DEBUG NDEBUG EIGEN_DONT_PARALLELIZE)
    add_test(NAME g1_ray_evidence_dirty COMMAND test_ray_evidence)
    add_test(NAME g1_ray_evidence_scan COMMAND test_ray_evidence --scan)
    add_test(NAME g1_ray_evidence_caps COMMAND test_ray_evidence --caps)
    add_test(NAME g1_ray_evidence_parallel_counts COMMAND test_ray_evidence --counts)
    add_test(NAME g1_ray_evidence_invalid_parameters COMMAND test_ray_evidence --invalid)
    set_tests_properties(g1_ray_evidence_dirty g1_ray_evidence_scan g1_ray_evidence_caps
        g1_ray_evidence_parallel_counts g1_ray_evidence_invalid_parameters PROPERTIES
        TIMEOUT 20 ENVIRONMENT "ROS_DOMAIN_ID=190;ROS_LOCALHOST_ONLY=1")
endif()

ament_auto_package()
