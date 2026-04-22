if(NOT TARGET qpOASES AND NOT TARGET qpOASES::qpOASES)
    add_subdirectory(
        ${ROBO_DEPLOY_THIRD_PARTY_DIR}/qpOASES
        ${CMAKE_CURRENT_BINARY_DIR}/third_party/qpOASES
    )
endif()

if(TARGET qpOASES::qpOASES)
    set(QPOASES_TARGET qpOASES::qpOASES)
else()
    set(QPOASES_TARGET qpOASES)
endif()

add_library(pd_controller_robo SHARED pd_controller.cc)
add_library(pd_controller::robo ALIAS pd_controller_robo)
add_library(contact_detection_robo SHARED contact_detection.cc)
add_library(contact_detection::robo ALIAS contact_detection_robo)
add_library(wbc_weight_robo SHARED wbc_weight.cc)
add_library(wbc_weight::robo ALIAS wbc_weight_robo)

target_compile_features(pd_controller_robo PUBLIC cxx_std_17)
target_compile_features(contact_detection_robo PUBLIC cxx_std_17)
target_compile_features(wbc_weight_robo PUBLIC cxx_std_17)

target_link_libraries(pd_controller_robo PUBLIC spdlog::spdlog Eigen3::Eigen)
target_link_libraries(
    contact_detection_robo PUBLIC
    robot_model::robo
    yaml-cpp
    spdlog::spdlog
    Eigen3::Eigen
)
target_link_libraries(
    wbc_weight_robo PUBLIC
    robot_model::robo
    pd_controller::robo
    yaml-cpp
    spdlog::spdlog
    Eigen3::Eigen
    ${QPOASES_TARGET}
)

target_include_directories(
    pd_controller_robo PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_include_directories(
    contact_detection_robo PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_include_directories(
    wbc_weight_robo PUBLIC
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
)

install(TARGETS pd_controller_robo contact_detection_robo wbc_weight_robo DESTINATION lib)

set(BASE_DIR ${CMAKE_SOURCE_DIR})
file(RELATIVE_PATH RELATIVE_PATH_TO_BASE ${BASE_DIR}
     ${CMAKE_CURRENT_SOURCE_DIR}
)
install(FILES wbc_parameters_sim.yaml wbc_parameters_physics.yaml DESTINATION ${RELATIVE_PATH_TO_BASE})
