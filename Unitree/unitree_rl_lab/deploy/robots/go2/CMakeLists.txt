cmake_minimum_required(VERSION 3.12)
project(go2_controller)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Boost REQUIRED COMPONENTS program_options)
find_package(yaml-cpp REQUIRED)

# Detect ONNX Runtime platform
set(ONNX_VERSION "1.22.0")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
    set(ONNX_PLATFORM "linux-aarch64")
else()
    set(ONNX_PLATFORM "linux-x64")
endif()
set(ONNX_DIR "${PROJECT_SOURCE_DIR}/../../thirdparty/onnxruntime-${ONNX_PLATFORM}-${ONNX_VERSION}")
message(STATUS "ONNX Runtime: ${ONNX_DIR}")

include_directories(
  /usr/include/eigen3
  /opt/unitree_robotics/include # unitree sdk
  /opt/unitree_robotics/include/ddscxx # dds
  /usr/local/include/iceoryx/v2.0.2 # dds
  include
  ${ONNX_DIR}/include
  ${PROJECT_SOURCE_DIR}/../../include/
)

link_libraries(
  libunitree_sdk2.a ddsc ddscxx rt pthread # dds
  libboost_program_options.a libyaml-cpp.a fmt
  ${ONNX_DIR}/lib/libonnxruntime.so
)

link_directories(
  /opt/unitree_robotics/lib
)

file(GLOB_RECURSE ADD_SRC_LIST
  src/*.cpp
)

add_library(${PROJECT_NAME}_lib ${ADD_SRC_LIST})
link_libraries(${PROJECT_NAME}_lib)

add_executable(go2_ctrl main.cpp)

add_executable(go2_circle_ctrl auto_circle_main.cpp)
