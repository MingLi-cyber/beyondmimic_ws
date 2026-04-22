find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(inference_robo SHARED inference.cc)
add_library(inference::robo ALIAS inference_robo)

target_include_directories(
    inference_robo PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${ROBO_DEPLOY_THIRD_PARTY_DIR}/onnxruntime/include
)
target_link_libraries(
    inference_robo PUBLIC 
    onnxruntime 
    Eigen3::Eigen 
    robot_model::robo 
    yaml-cpp 
    spdlog::spdlog
    rclcpp::rclcpp
    std_msgs::std_msgs__rosidl_typesupport_cpp
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
)

install(TARGETS inference_robo DESTINATION lib)
