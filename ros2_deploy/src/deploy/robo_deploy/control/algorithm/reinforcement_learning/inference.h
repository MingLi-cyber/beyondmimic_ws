#pragma once

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include "../../robot_model.h"
#include "../../keyword_resolver.h"

#include <onnxruntime/onnxruntime_cxx_api.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <yaml-cpp/yaml.h>
#include <spdlog/spdlog.h>
#include <Eigen/Dense>

namespace robo
{
  class Inference
  {
  public:
    Inference();
    ~Inference();
    void Initialize(RobotModel &robot_model);
    Eigen::VectorXd Update(RobotModel &robot_model);  // returns actions in pin order

  private:
    void LoadParameters();
    void LoadModel();
    void BuildIdxMapping(const std::vector<std::string> &joint_names);

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_obs_base_ang_vel_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_obs_projected_gravity_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_obs_last_action_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_obs_gait_phase_;

    std::vector<std::string> isaac_joint_names_;
    std::array<int, kNumJoints> idx_pin_to_isaac_;
    std::array<int, kNumJoints> idx_isaac_to_pin_;

    int64_t batch_size_;
    int64_t num_actor_obs_;
    int64_t input_tensor_size_;

    // Parameters
    double obs_scale_lin_vel_;
    double obs_scale_ang_vel_;
    double obs_scale_dof_pos_;
    double obs_scale_dof_vel_;
    double obs_scale_quat_;
    double obs_clip_;
    double action_clip_;
    double action_scale_;

    // Decimation
    double sim_dt_;
    int decimation_;
    int control_count_;
    double inference_dt_;

    // Gait
    double gait_period_;
    double gait_indices_ = 0.0; // rolling phase in [0, 1), advanced every sim step

    // Observation / command
    Eigen::VectorXd default_q_; // isaac order, size kNumJoints
    Eigen::Vector3d command_;
    Eigen::VectorXd actions_; // isaac order, size kNumJoints

    // ONNX Runtime
    std::string model_path_;
    std::string input_name_;
    std::string output_name_;
    Ort::Env env_;
    Ort::Session session_;

    YAML::Node config_;
  };
} // namespace robo
