cmake_minimum_required(VERSION 3.16)

project(robo_deploy)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(joint_interfaces REQUIRED)
find_package(spdlog REQUIRED)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm|aarch64)")
    set(ROBO_DEPLOY_ARCH_DIR arm64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|i[3-6]86)")
    set(ROBO_DEPLOY_ARCH_DIR x86)
else()
    message(FATAL_ERROR
        "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}"
    )
endif()

set(
    ROBO_DEPLOY_THIRD_PARTY_DIR
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../third_party/${ROBO_DEPLOY_ARCH_DIR}
)

if(NOT TARGET pinocchio AND NOT TARGET pinocchio::pinocchio)
    add_subdirectory(
        ${ROBO_DEPLOY_THIRD_PARTY_DIR}/pinocchio
        ${CMAKE_CURRENT_BINARY_DIR}/third_party/pinocchio
    )
endif()

if(NOT TARGET onnxruntime AND NOT TARGET onnxruntime::onnxruntime)
    add_subdirectory(
        ${ROBO_DEPLOY_THIRD_PARTY_DIR}/onnxruntime
        ${CMAKE_CURRENT_BINARY_DIR}/third_party/onnxruntime
    )
endif()

if(NOT TARGET ruckig AND NOT TARGET ruckig::ruckig)
    add_subdirectory(
        ${ROBO_DEPLOY_THIRD_PARTY_DIR}/ruckig
        ${CMAKE_CURRENT_BINARY_DIR}/third_party/ruckig
    )
endif()

option(
    ROBO_DEPLOY_BUILD_LEGACY_CONTROL
    "Build legacy deploy controllers, modes and training-era dependencies."
    OFF
)

add_subdirectory(math)
add_subdirectory(control)
add_executable(robo_deploy robo_deploy.cc)
target_compile_features(robo_deploy PUBLIC cxx_std_17)
target_link_libraries(robo_deploy fsm::robo)
if(TARGET joint_interfaces::joint_interfaces__rosidl_typesupport_fastrtps_cpp)
    target_link_libraries(robo_deploy
                          joint_interfaces::joint_interfaces__rosidl_typesupport_fastrtps_cpp)
endif()
ament_target_dependencies(
    robo_deploy
    rclcpp
    sensor_msgs
    diagnostic_msgs
    joint_interfaces
)

install(TARGETS robo_deploy DESTINATION bin)
install(TARGETS robo_deploy DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
