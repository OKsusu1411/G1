cmake_minimum_required(VERSION 3.16)  # Ubuntu 20.04 on the Jetson
project(g1_deployment LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------------------------------- Dependencies
# Nothing is downloaded or installed here. See docs/build.md for the versions and where to get them.
set(UNITREE_SDK2_DIR "$ENV{HOME}/Repos/unitree_sdk2" CACHE PATH "Checkout of unitree_sdk2")
set(ONNXRUNTIME_ROOT "$ENV{HOME}/onnxruntime" CACHE PATH "Unpacked official ONNX Runtime 1.22.0 CPU package")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(SDK_ARCH aarch64)
else()
  set(SDK_ARCH x86_64)
endif()
set(SDK_LIB "${UNITREE_SDK2_DIR}/lib/${SDK_ARCH}")
set(DDS_LIB "${UNITREE_SDK2_DIR}/thirdparty/lib/${SDK_ARCH}")
foreach(file "${SDK_LIB}/libunitree_sdk2.a" "${DDS_LIB}/libddsc.so" "${DDS_LIB}/libddscxx.so")
  if(NOT EXISTS "${file}")
    message(FATAL_ERROR "missing ${file}: set UNITREE_SDK2_DIR to a checkout of unitree_sdk2")
  endif()
endforeach()
if(NOT EXISTS "${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so")
  message(FATAL_ERROR "missing ${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so: set ONNXRUNTIME_ROOT")
endif()
file(STRINGS "${ONNXRUNTIME_ROOT}/VERSION_NUMBER" ORT_VERSION)
if(NOT ORT_VERSION STREQUAL "1.22.0")
  message(FATAL_ERROR "ONNX Runtime 1.22.0 is required, found ${ORT_VERSION}")
endif()

find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)
set(YAML_CPP yaml-cpp)  # name of the target up to version 0.7
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP yaml-cpp::yaml-cpp)
endif()

# The SDK is used as it is delivered: one static library and its own two CycloneDDS libraries.
add_library(unitree_sdk INTERFACE)
target_include_directories(unitree_sdk SYSTEM INTERFACE "${UNITREE_SDK2_DIR}/include"
  "${UNITREE_SDK2_DIR}/thirdparty/include" "${UNITREE_SDK2_DIR}/thirdparty/include/ddscxx")
target_link_libraries(unitree_sdk INTERFACE "${SDK_LIB}/libunitree_sdk2.a" "${DDS_LIB}/libddsc.so"
  "${DDS_LIB}/libddscxx.so" Threads::Threads rt)

add_library(onnxruntime INTERFACE)
target_include_directories(onnxruntime SYSTEM INTERFACE "${ONNXRUNTIME_ROOT}/include")
target_link_libraries(onnxruntime INTERFACE "${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so")

# ROS 2 puts another CycloneDDS on LD_LIBRARY_PATH. Old-style RPATH is searched before that variable, and also for the
# libraries of our libraries, so our programs always use the DDS of the SDK. Nothing else on the computer changes.
add_link_options("LINKER:--disable-new-dtags")

# -------------------------------------------------------------------------------------------------------- Programs
# io.cpp is compiled twice: its receiving side into g1_base, its sending side (G1_IO_TRANSMIT) into g1_io_transmit,
# which only g1_control contains. The two sides never share an object file.
add_library(g1_base STATIC src/g1_23dof/io.cpp src/g1_23dof/gamepad.cpp  # receives; authority.cpp also releases
  src/g1_23dof/authority.cpp)
target_include_directories(g1_base PUBLIC include)
target_link_libraries(g1_base PUBLIC unitree_sdk)

add_library(g1_io_transmit OBJECT src/g1_23dof/io.cpp)  # sends LowCmd
target_compile_definitions(g1_io_transmit PRIVATE G1_IO_TRANSMIT)
target_link_libraries(g1_io_transmit PRIVATE g1_base)  # include directories and the SDK

add_library(g1_control STATIC $<TARGET_OBJECTS:g1_io_transmit> src/g1_23dof/controller.cpp src/g1_23dof/fsm.cpp
  src/g1_23dof/policy.cpp)
target_link_libraries(g1_control PUBLIC g1_base onnxruntime ${YAML_CPP})

add_executable(g1_ctrl src/g1_23dof/main.cpp)
target_link_libraries(g1_ctrl PRIVATE g1_control)

# Read-only: not linked with g1_control, so it contains no code that could command a motor.
add_executable(g1_diagnostics tools/diagnostics.cpp)
target_link_libraries(g1_diagnostics PRIVATE g1_base)

foreach(target g1_base g1_io_transmit g1_control g1_ctrl g1_diagnostics)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion)
endforeach()
target_compile_definitions(g1_ctrl PRIVATE G1_CONFIG_FILE="${CMAKE_SOURCE_DIR}/config/g1_23dof.yaml")

# ----------------------------------------------------------------------------------------------------------- Tests
option(G1_BUILD_TESTS "Build the tests (no test needs or uses a robot)" ON)
if(G1_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
