add_library(joint_planner_robo SHARED joint_planner.cc)
add_library(joint_planner::robo ALIAS joint_planner_robo)

target_compile_features(joint_planner_robo PUBLIC cxx_std_17 PRIVATE cxx_std_20)
target_link_libraries(
    joint_planner_robo
    PUBLIC Eigen3::Eigen
           ${RUCKIG_TARGET}
           spdlog::spdlog
)
target_include_directories(
    joint_planner_robo
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
           ${CMAKE_CURRENT_SOURCE_DIR}/..
)

install(TARGETS joint_planner_robo DESTINATION lib)
