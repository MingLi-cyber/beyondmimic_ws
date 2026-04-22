cmake_minimum_required(VERSION 3.16)
project(robo_deploy_test)

find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)

set(DEPLOY_REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm|aarch64)")
    set(ROBO_DEPLOY_TEST_ARCH_DIR arm64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|i[3-6]86)")
    set(ROBO_DEPLOY_TEST_ARCH_DIR x86)
else()
    message(FATAL_ERROR
        "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}"
    )
endif()

set(
    ROBO_DEPLOY_TEST_THIRD_PARTY_DIR
    ${DEPLOY_REPO_ROOT}/third_party/${ROBO_DEPLOY_TEST_ARCH_DIR}
)

if(NOT TARGET robo_math)
    add_subdirectory(${DEPLOY_REPO_ROOT}/src/deploy/robo_deploy/math
                     ${CMAKE_CURRENT_BINARY_DIR}/math)
endif()

if(NOT TARGET yaml-cpp AND NOT TARGET yaml-cpp::yaml-cpp)
    add_subdirectory(${ROBO_DEPLOY_TEST_THIRD_PARTY_DIR}/yaml-cpp
                     ${CMAKE_CURRENT_BINARY_DIR}/third_party/yaml-cpp)
endif()

if(NOT TARGET qpOASES AND NOT TARGET qpOASES::qpOASES)
    add_subdirectory(${ROBO_DEPLOY_TEST_THIRD_PARTY_DIR}/qpOASES
                     ${CMAKE_CURRENT_BINARY_DIR}/third_party/qpOASES)
endif()

if(NOT TARGET pinocchio AND NOT TARGET pinocchio::pinocchio)
    add_subdirectory(${ROBO_DEPLOY_TEST_THIRD_PARTY_DIR}/pinocchio
                     ${CMAKE_CURRENT_BINARY_DIR}/third_party/pinocchio)
endif()

if(TARGET pinocchio::pinocchio)
    set(PINOCCHIO_TARGET pinocchio::pinocchio)
else()
    set(PINOCCHIO_TARGET pinocchio)
endif()

if(NOT TARGET ruckig AND NOT TARGET ruckig::ruckig)
    add_subdirectory(${ROBO_DEPLOY_TEST_THIRD_PARTY_DIR}/ruckig
                     ${CMAKE_CURRENT_BINARY_DIR}/third_party/ruckig)
endif()

set(
    ROBO_DEPLOY_TEST_TARGETS
    yaml_cpp_test
    eigen_test
    qpOASES_test
    pinocchio_test
    spdlog_test
    math_test
    talker
    listener
    joy_listener_test
    thread_test
    resolve_keyword_test
    joint_planner_test
)

add_executable(yaml_cpp_test yaml_cpp_test.cc)
add_executable(eigen_test eigen_test.cc)
add_executable(qpOASES_test qpOASES_test.cc)
add_executable(pinocchio_test pinocchio_test.cc)
add_executable(spdlog_test spdlog_test.cc)
add_executable(math_test math_test.cc)
add_executable(talker publisher_lambda_function.cpp)
add_executable(listener subscriber_lambda_function.cpp)
add_executable(joy_listener_test joy_listener_test.cc)
add_executable(thread_test thread_test.cc)
add_executable(resolve_keyword_test resolve_keyword_test.cc)
add_executable(joint_planner_test 
    joint_planner_test.cc 
    ${DEPLOY_REPO_ROOT}/src/deploy/robo_deploy/control/planner/joint_planner.cc
)

foreach(test_target ${ROBO_DEPLOY_TEST_TARGETS})
    target_compile_features(${test_target} PUBLIC cxx_std_20)
    target_compile_definitions(
        ${test_target}
        PRIVATE ROBO_DEPLOY_WORKSPACE_ROOT="${DEPLOY_REPO_ROOT}"
    )
    set_target_properties(${test_target} PROPERTIES
        INSTALL_RPATH "$ORIGIN/../../lib"
    )
endforeach()

target_link_libraries(yaml_cpp_test PUBLIC yaml-cpp Eigen3::Eigen)
target_link_libraries(eigen_test PUBLIC Eigen3::Eigen spdlog::spdlog)
target_link_libraries(qpOASES_test PUBLIC Eigen3::Eigen qpOASES spdlog::spdlog)
target_link_libraries(
    pinocchio_test
    PUBLIC Eigen3::Eigen ${PINOCCHIO_TARGET} spdlog::spdlog
)
target_link_libraries(spdlog_test PUBLIC spdlog::spdlog)
target_link_libraries(math_test PUBLIC robo_math Eigen3::Eigen spdlog::spdlog)
target_link_libraries(talker Eigen3::Eigen)
target_link_libraries(listener Eigen3::Eigen)
target_link_libraries(thread_test Threads::Threads)
target_link_libraries(resolve_keyword_test PUBLIC yaml-cpp spdlog::spdlog)
target_include_directories(resolve_keyword_test PUBLIC ${DEPLOY_REPO_ROOT})
target_link_libraries(joint_planner_test PUBLIC ruckig Eigen3::Eigen spdlog::spdlog)
target_include_directories(joint_planner_test PUBLIC ${DEPLOY_REPO_ROOT})
ament_target_dependencies(talker rclcpp std_msgs)
ament_target_dependencies(listener rclcpp std_msgs)
ament_target_dependencies(joy_listener_test rclcpp sensor_msgs)

target_include_directories(math_test PUBLIC ${DEPLOY_REPO_ROOT}/src/deploy/robo_deploy/math)

install(
    TARGETS ${ROBO_DEPLOY_TEST_TARGETS}
    DESTINATION bin/test
)

if(TARGET mujoco::libsimulate AND TARGET mujoco::mujoco AND TARGET glfw)
    add_executable(mujoco_test mujoco_test.cc)
    target_link_libraries(
        mujoco_test PUBLIC mujoco::libsimulate mujoco::mujoco glfw Threads::Threads
    )
    target_compile_features(mujoco_test PUBLIC cxx_std_17)
    target_compile_definitions(
        mujoco_test
        PRIVATE ROBO_DEPLOY_WORKSPACE_ROOT="${DEPLOY_REPO_ROOT}"
    )
    set_target_properties(mujoco_test PROPERTIES
        INSTALL_RPATH "$ORIGIN/../../lib"
    )
    install(TARGETS mujoco_test DESTINATION bin/test)
endif()
