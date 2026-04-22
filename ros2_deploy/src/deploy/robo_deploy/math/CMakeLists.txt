set(SOURCE math_utils.cc trajectory_interpolation.cc)
add_library(robo_math SHARED ${SOURCE})
target_link_libraries(robo_math PUBLIC Eigen3::Eigen)
target_include_directories(robo_math PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_library(kalman_filter_robo SHARED kalman_filter.cc)
add_library(kalman_filter::robo ALIAS kalman_filter_robo)
target_compile_features(kalman_filter_robo PUBLIC cxx_std_17)
target_link_libraries(kalman_filter_robo PUBLIC Eigen3::Eigen)
target_include_directories(kalman_filter_robo PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

install(TARGETS robo_math kalman_filter_robo DESTINATION lib)
