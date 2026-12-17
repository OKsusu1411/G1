cmake_minimum_required(VERSION 3.16)
project(g1_deployment LANGUAGES CXX)

set(UNITREE_SDK2_DIR "/home/unitree/Repos/unitree_sdk2" CACHE PATH
    "Path to a Unitree SDK2 checkout")
if(NOT EXISTS "${UNITREE_SDK2_DIR}/include/unitree/robot/channel/channel_subscriber.hpp")
    message(FATAL_ERROR "Set UNITREE_SDK2_DIR to a Unitree SDK2 checkout")
endif()

set(BUILD_EXAMPLES OFF CACHE BOOL "Build Unitree SDK2 examples")
add_subdirectory("${UNITREE_SDK2_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/unitree_sdk2" EXCLUDE_FROM_ALL)

find_package(yaml-cpp CONFIG REQUIRED)

add_executable(g1_control
    g1_control/src/logger.cpp
    g1_control/src/g1_23dof/io.cpp
)
target_include_directories(g1_control PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/g1_control/lib/g1_23dof"
)
target_compile_features(g1_control PRIVATE cxx_std_17)
set_target_properties(g1_control PROPERTIES CXX_EXTENSIONS OFF)
if(TARGET yaml-cpp::yaml-cpp)
    set(G1_YAML_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
    set(G1_YAML_TARGET yaml-cpp)
else()
    message(FATAL_ERROR "yaml-cpp package did not export a CMake target")
endif()
target_link_libraries(g1_control PRIVATE unitree_sdk2 ${G1_YAML_TARGET})

# ROS 2 may place a different libddsc.so.0 on LD_LIBRARY_PATH. Keep SDK2's
# C and C++ Cyclone DDS libraries together, including transitive loads.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options(g1_control PRIVATE "LINKER:--disable-new-dtags")
endif()

option(BUILD_G1_POLICY "Build the ONNX Runtime policy controller" OFF)
if(BUILD_G1_POLICY)
    set(ONNXRUNTIME_ROOT "" CACHE PATH "Path to an ONNX Runtime CPU distribution")
    find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
        HINTS "${ONNXRUNTIME_ROOT}"
        PATH_SUFFIXES include include/onnxruntime/core/session)
    find_library(ONNXRUNTIME_LIBRARY onnxruntime
        HINTS "${ONNXRUNTIME_ROOT}"
        PATH_SUFFIXES lib lib64)
    if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
        message(FATAL_ERROR "Set ONNXRUNTIME_ROOT to an ONNX Runtime CPU distribution")
    endif()

    add_executable(g1_policy
        g1_control/src/g1_control.cpp
        g1_control/src/g1_23dof/io.cpp
        g1_control/src/g1_23dof/pd_controller.cpp
        g1_control/src/g1_23dof/policy.cpp)
    target_include_directories(g1_policy PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/g1_control/lib/g1_23dof"
        "${ONNXRUNTIME_INCLUDE_DIR}")
    target_compile_features(g1_policy PRIVATE cxx_std_17)
    set_target_properties(g1_policy PROPERTIES CXX_EXTENSIONS OFF)
    target_link_libraries(g1_policy PRIVATE unitree_sdk2 ${G1_YAML_TARGET} "${ONNXRUNTIME_LIBRARY}")
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_link_options(g1_policy PRIVATE "LINKER:--disable-new-dtags")
    endif()
endif()
