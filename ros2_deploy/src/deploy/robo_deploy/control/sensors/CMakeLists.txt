add_library(imu_robo SHARED imu.cc)
add_library(imu::robo ALIAS imu_robo)

add_library(joystick_robo SHARED joystick.cc)
add_library(joystick::robo ALIAS joystick_robo)

target_compile_features(imu_robo PUBLIC cxx_std_17)
target_compile_features(joystick_robo PUBLIC cxx_std_17)

target_link_libraries(imu_robo PUBLIC Eigen3::Eigen kalman_filter::robo robo_math)
target_link_libraries(joystick_robo PUBLIC Eigen3::Eigen spdlog::spdlog)

target_include_directories(imu_robo PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../../math
)
target_include_directories(joystick_robo PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

install(TARGETS imu_robo joystick_robo DESTINATION lib)
