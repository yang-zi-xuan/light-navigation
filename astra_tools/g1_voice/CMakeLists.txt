cmake_minimum_required(VERSION 3.16)
project(g1_voice_speaker LANGUAGES CXX)

set(UNITREE_SDK2_ROOT "" CACHE PATH "Unitree SDK2 installation with G1 AudioClient")
find_path(SDK_INCLUDE unitree/robot/g1/audio/g1_audio_client.hpp
  HINTS "${UNITREE_SDK2_ROOT}/include")
find_library(SDK_LIBRARY unitree_sdk2
  HINTS "${UNITREE_SDK2_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}" "${UNITREE_SDK2_ROOT}/lib")
find_path(DDS_INCLUDE dds/dds.h)
find_path(DDS_CXX_INCLUDE dds/dds.hpp PATH_SUFFIXES ddscxx)
find_library(DDS_LIBRARY ddsc)
find_library(DDS_CXX_LIBRARY ddscxx)
find_path(JSON_INCLUDE nlohmann/json.hpp)
foreach(dependency SDK_INCLUDE SDK_LIBRARY DDS_INCLUDE DDS_CXX_INCLUDE DDS_LIBRARY DDS_CXX_LIBRARY JSON_INCLUDE)
  if(NOT ${dependency})
    message(FATAL_ERROR "G1 voice build requires ${dependency}")
  endif()
endforeach()
find_package(Threads REQUIRED)

add_executable(g1_voice_speaker speaker.cpp)
target_compile_features(g1_voice_speaker PRIVATE cxx_std_17)
target_include_directories(g1_voice_speaker PRIVATE
  "${SDK_INCLUDE}" "${DDS_INCLUDE}" "${DDS_CXX_INCLUDE}" "${JSON_INCLUDE}")
target_link_libraries(g1_voice_speaker PRIVATE
  "${SDK_LIBRARY}" "${DDS_CXX_LIBRARY}" "${DDS_LIBRARY}" Threads::Threads)
