cmake_minimum_required(VERSION 3.16)
project(g1_deployment LANGUAGES CXX)

set(UNITREE_SDK2_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../unitree_sdk2" CACHE PATH
    "Path to a Unitree SDK2 checkout")
if(NOT EXISTS "${UNITREE_SDK2_DIR}/include/unitree/robot/channel/channel_subscriber.hpp")
    message(FATAL_ERROR "Set UNITREE_SDK2_DIR to a Unitree SDK2 checkout")
endif()

set(BUILD_EXAMPLES OFF CACHE BOOL "Build Unitree SDK2 examples")
add_subdirectory("${UNITREE_SDK2_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/unitree_sdk2" EXCLUDE_FROM_ALL)

add_executable(g1_proprioception
    g1_control/src/logger.cpp
    g1_control/src/g1_23dof/io.cpp
)
target_include_directories(g1_proprioception PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/g1_control/lib/g1_23dof"
)
target_compile_features(g1_proprioception PRIVATE cxx_std_17)
set_target_properties(g1_proprioception PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(g1_proprioception PRIVATE unitree_sdk2)

# ROS 2 may place a different libddsc.so.0 on LD_LIBRARY_PATH. Keep SDK2's
# C and C++ Cyclone DDS libraries together, including transitive loads.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options(g1_proprioception PRIVATE "LINKER:--disable-new-dtags")
endif()
