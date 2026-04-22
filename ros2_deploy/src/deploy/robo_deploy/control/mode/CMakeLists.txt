set(SOURCE damping_mode.cc rl_gait_mode.cc stand_mode.cc)

add_library(modes_robo SHARED ${SOURCE})
add_library(modes::robo ALIAS modes_robo)

target_link_libraries(
    modes_robo
    robot_model::robo
    pd_controller::robo
    wbc_weight::robo
    contact_detection::robo
    inference::robo
    joint_planner::robo
)

ament_target_dependencies(modes_robo rclcpp sensor_msgs)

target_include_directories(
    modes_robo PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${ROBO_DEPLOY_THIRD_PARTY_DIR}/onnxruntime/include
)

install(TARGETS modes_robo DESTINATION lib)

set(BASE_DIR ${CMAKE_SOURCE_DIR})
file(RELATIVE_PATH RELATIVE_PATH_TO_BASE ${BASE_DIR}
     ${CMAKE_CURRENT_SOURCE_DIR}
)
install(FILES mode_parameters.yaml DESTINATION ${RELATIVE_PATH_TO_BASE})
