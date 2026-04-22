add_subdirectory(algorithm)
add_subdirectory(sensors)
add_subdirectory(mode)

if(TARGET ruckig::ruckig)
    set(RUCKIG_TARGET ruckig::ruckig)
elseif(TARGET ruckig)
    set(RUCKIG_TARGET ruckig)
else()
    find_package(ruckig REQUIRED CONFIG)
    set(RUCKIG_TARGET ruckig::ruckig)
endif()

add_subdirectory(planner)

if(TARGET pinocchio::pinocchio)
    set(PINOCCHIO_TARGET pinocchio::pinocchio)
elseif(TARGET pinocchio)
    set(PINOCCHIO_TARGET pinocchio)
else()
    find_package(pinocchio REQUIRED CONFIG)
    set(PINOCCHIO_TARGET pinocchio::pinocchio)
endif()

add_library(robot_model_robo SHARED robot_model.cc)
add_library(robot_model::robo ALIAS robot_model_robo)

target_compile_features(robot_model_robo PUBLIC cxx_std_17)
target_link_libraries(
    robot_model_robo
    PUBLIC Eigen3::Eigen
           ${PINOCCHIO_TARGET}
           imu::robo
           joystick::robo
           robo_math
           yaml-cpp
           spdlog::spdlog
)
target_include_directories(
    robot_model_robo
    PUBLIC ${CMAKE_SOURCE_DIR}
           ${CMAKE_CURRENT_SOURCE_DIR}
           ${CMAKE_CURRENT_SOURCE_DIR}/sensors
)

add_library(fsm_robo SHARED fsm.cc)
add_library(fsm::robo ALIAS fsm_robo)

target_compile_features(fsm_robo PUBLIC cxx_std_17)
target_link_libraries(fsm_robo PUBLIC robot_model::robo modes::robo)
target_include_directories(fsm_robo PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

install(TARGETS robot_model_robo fsm_robo DESTINATION lib)
