cmake_minimum_required(VERSION 3.16)

project(mujoco_simulator LANGUAGES C CXX)

# Set variable paths
set(SIMULATION_MUJOCO_DIR ${CMAKE_CURRENT_SOURCE_DIR})
get_filename_component(WORKSPACE_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../.. ABSOLUTE)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm|aarch64)")
  set(THIRD_PARTY_ARCH_DIR arm64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|i[3-6]86)")
  set(THIRD_PARTY_ARCH_DIR x86)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

set(THIRD_PARTY_DIR ${WORKSPACE_ROOT}/third_party/${THIRD_PARTY_ARCH_DIR})

# Some necessary settings
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Add third-party libraries as subdirectories to get their targets
add_subdirectory(${THIRD_PARTY_DIR}/eigen ${CMAKE_CURRENT_BINARY_DIR}/eigen)
add_subdirectory(${THIRD_PARTY_DIR}/yaml-cpp ${CMAKE_CURRENT_BINARY_DIR}/yaml-cpp)
add_subdirectory(${THIRD_PARTY_DIR}/mujoco ${CMAKE_CURRENT_BINARY_DIR}/mujoco)

# Set cmake paths for other modules
list(APPEND CMAKE_MODULE_PATH ${SIMULATION_MUJOCO_DIR}/simulate/cmake)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(joint_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

# Find standard system dependencies
find_package(glfw3 REQUIRED)

# Configure the MuJoCo simulation library
set(SIMULATE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/simulate)
set(DEXFORCE_ROBOTICS_THIRD_PARTY ${THIRD_PARTY_DIR}/mujoco)

# Add directory with proper configuration
add_subdirectory(${SIMULATE_DIR})

# ROS2 executable
add_executable(mujoco_simulator
  src/main.cc
  src/ros_interface.cc
  src/config_loader.cc
  src/sim_manager.cc
)

target_include_directories(mujoco_simulator PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${SIMULATE_DIR}
)

target_link_libraries(mujoco_simulator
  mujoco::mujoco
  libsimulate
  yaml-cpp
  eigen
  Threads::Threads
  ${CMAKE_DL_LIBS}
)

ament_target_dependencies(mujoco_simulator
  rclcpp
  joint_interfaces
  sensor_msgs
)

install(TARGETS
  mujoco_simulator
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  ${CMAKE_CURRENT_SOURCE_DIR}/../assets
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
