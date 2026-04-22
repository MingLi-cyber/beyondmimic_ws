# CMakeLists.txt for the MuJoCo simulate library in a ROS2 package
# This matches the LCM version's configuration for third-party libraries.

set(LODEPNG_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/lodepng)
set(LODEPNG_SRCS ${LODEPNG_SOURCE_DIR}/lodepng.cpp)
set(LODEPNG_HEADERS ${LODEPNG_SOURCE_DIR}/lodepng.h)

if(NOT TARGET lodepng)
  add_library(lodepng STATIC ${LODEPNG_HEADERS} ${LODEPNG_SRCS})
  target_include_directories(lodepng PUBLIC ${LODEPNG_SOURCE_DIR})
endif()

# Platform UI adapter library
add_library(platform_ui_adapter OBJECT
  ${CMAKE_CURRENT_SOURCE_DIR}/glfw_adapter.cc
  ${CMAKE_CURRENT_SOURCE_DIR}/glfw_dispatch.cc
  ${CMAKE_CURRENT_SOURCE_DIR}/platform_ui_adapter.cc
)

target_include_directories(platform_ui_adapter PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${DEXFORCE_ROBOTICS_THIRD_PARTY}/include
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(platform_ui_adapter PUBLIC mujoco)

# Main simulate library
add_library(libsimulate STATIC $<TARGET_OBJECTS:platform_ui_adapter>)

# Set output name to "simulate"
set_target_properties(libsimulate PROPERTIES OUTPUT_NAME simulate)

target_sources(libsimulate
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/simulate.h
    ${CMAKE_CURRENT_SOURCE_DIR}/array_safety.h
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/simulate.cc
)

target_include_directories(libsimulate PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${LODEPNG_SOURCE_DIR}
  ${DEXFORCE_ROBOTICS_THIRD_PARTY}/include
  ${EIGEN3_INCLUDE_DIRS}
)

# Set library paths from parent CMakeLists.txt
set(MUJOCO_LIB "${DEXFORCE_ROBOTICS_THIRD_PARTY}/lib/libmujoco.so")

# Link against dependencies
target_link_libraries(libsimulate PUBLIC
  lodepng
  platform_ui_adapter
  ${MUJOCO_LIB}
  glfw
  ${CMAKE_DL_LIBS}
)

# Make sure to export the library with position independent code
set_target_properties(libsimulate PROPERTIES POSITION_INDEPENDENT_CODE ON)
