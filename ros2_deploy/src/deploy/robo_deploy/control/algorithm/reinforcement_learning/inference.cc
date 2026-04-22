#include "inference.h"

#include <cmath>
#include <spdlog/fmt/ostr.h>

namespace robo
{
  Inference::Inference()
      : env_(ORT_LOGGING_LEVEL_WARNING, "ROBO_Policy_Inference"),
        session_(nullptr)
  {
    LoadParameters();
    input_tensor_size_ = batch_size_ * num_actor_obs_;

    command_ = Eigen::Vector3d::Zero();
    actions_ = Eigen::VectorXd::Zero(kNumJoints);

    control_count_ = 0;

    LoadModel();
  }

  Inference::~Inference() = default;

  void Inference::Initialize(RobotModel &robot_model)
  {
    if (!node_)
    {
      node_ = std::make_shared<rclcpp::Node>("inference_debug_node");
      pub_obs_base_ang_vel_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>("/inference/obs/base_ang_vel", 10);
      pub_obs_projected_gravity_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>("/inference/obs/projected_gravity", 10);
      pub_obs_last_action_ = node_->create_publisher<sensor_msgs::msg::JointState>("/inference/obs/last_action_isaac", 10);
      pub_obs_gait_phase_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>("/inference/obs/gait_phase", 10);
    }

    BuildIdxMapping(robot_model.joint_names());

    const auto &default_q_node = config_["default_joint_pos"];

    default_q_ = Eigen::VectorXd::Zero(kNumJoints);

    for (int isaac_idx = 0; isaac_idx < kNumJoints; ++isaac_idx)
    {
      const std::string &name = isaac_joint_names_[isaac_idx];
      default_q_[isaac_idx] = default_q_node[ResolveKeyword(name, default_q_node, "default_joint_pos")].as<double>();
      // spdlog::info("[Inference] Default joint pos for isaac joint {} (id {}) is {}", name, isaac_idx, default_q_[isaac_idx]);
    }

    spdlog::info("[Inference] Initialized with {} joints", kNumJoints);
  }

  void Inference::BuildIdxMapping(const std::vector<std::string> &joint_names)
  {
    idx_pin_to_isaac_.fill(-1);
    idx_isaac_to_pin_.fill(-1);

    for (int isaac_idx = 0; isaac_idx < kNumJoints; ++isaac_idx)
    {
      auto it = std::find(joint_names.begin(), joint_names.end(), isaac_joint_names_[isaac_idx]);
      if (it == joint_names.end())
        throw std::runtime_error("[Inference] Joint name '" + isaac_joint_names_[isaac_idx] +
                                 "' not found in robot joint names");
      const int pin_idx = static_cast<int>(std::distance(joint_names.begin(), it));
      idx_isaac_to_pin_[isaac_idx] = pin_idx;
      idx_pin_to_isaac_[pin_idx] = isaac_idx;
      // spdlog::info("[Inference] Mapping isaac joint {} id {} to pin index {}", isaac_joint_names_[isaac_idx], isaac_idx, pin_idx);
    }
  }

  void Inference::LoadParameters()
  {
    std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
    config_ = YAML::LoadFile(workspacePath + "/src/deploy/config/l1/param/inference.yaml");

    model_path_ = workspacePath + "/" + config_["onnx_file"].as<std::string>();

    sim_dt_ = config_["simulation_dt"].as<double>();
    decimation_ = config_["control_decimation"].as<int>();
    inference_dt_ = sim_dt_ * decimation_;

    num_actor_obs_ = config_["num_observations"].as<int>();
    batch_size_ = 1;
    input_tensor_size_ = batch_size_ * num_actor_obs_;

    gait_period_ = config_["gait"]["period"].as<double>();

    obs_scale_lin_vel_ = config_["obs_scale"]["lin_vel"].as<double>();
    obs_scale_ang_vel_ = config_["obs_scale"]["ang_vel"].as<double>();
    obs_scale_dof_pos_ = config_["obs_scale"]["dof_pos"].as<double>();
    obs_scale_dof_vel_ = config_["obs_scale"]["dof_vel"].as<double>();
    obs_scale_quat_ = config_["obs_scale"]["quat"].as<double>();

    obs_clip_ = config_["obs_clip"].as<double>();
    action_clip_ = config_["action_clip"].as<double>();
    action_scale_ = config_["action_scale"].as<double>();

    isaac_joint_names_ = config_["isaac_joint_name"].as<std::vector<std::string>>();
  }

  void Inference::LoadModel()
  {
    Ort::SessionOptions session_options;
    spdlog::info("[Inference] Loading model from {}", model_path_);
    try
    {
      session_ = Ort::Session(env_, model_path_.c_str(), session_options);
    }
    catch (const Ort::Exception &e)
    {
      spdlog::error("[Inference] Failed to load ONNX model: {}", e.what());
      throw;
    }

    // Print actual input/output names so mismatches are obvious
    Ort::AllocatorWithDefaultOptions allocator;
    // spdlog::info("[Inference] Model inputs:");
    for (std::size_t i = 0; i < session_.GetInputCount(); ++i)
    {
      auto name = session_.GetInputNameAllocated(i, allocator);
      // spdlog::info("  [{}] {}", i, name.get());
      if (i == 0)
        input_name_ = name.get();
    }
    // spdlog::info("[Inference] Model outputs:");
    for (std::size_t i = 0; i < session_.GetOutputCount(); ++i)
    {
      auto name = session_.GetOutputNameAllocated(i, allocator);
      // spdlog::info("  [{}] {}", i, name.get());
      if (i == 0)
        output_name_ = name.get();
    }
  }

  Eigen::VectorXd Inference::Update(RobotModel &robot_model)
  {
    // Advance gait phase every sim step (never reset)
    const double result = std::fmod(gait_indices_ + robot_model.loop_dt / gait_period_, 1.0);
    gait_indices_ = (std::abs(result) < 1e-6) ? 0.0 : result;

    const int step_count = static_cast<int>(std::round(inference_dt_ / robot_model.loop_dt));
    spdlog::info("[Inference] step_count = {}", step_count);
    // ++control_count_;
    // if (control_count_ >= step_count)
    // {
    //   control_count_ = 0;

    Eigen::Vector3d projected_gravity = robot_model.R_BW * Eigen::Vector3d(0.0, 0.0, -1.0);

    command_[0] = 1.0;
    // command_[0] = robot_model.joy_cmd().linear_x;
    command_[1] = robot_model.joy_cmd().linear_y;
    command_[2] = robot_model.joy_cmd().angular_z;

    Eigen::Vector3d base_ang_vel = robot_model.qdot.segment(3, 3);

    // Reorder from pin order to isaac order
    Eigen::VectorXd delta_q_isaac(kNumJoints), dof_vel_isaac(kNumJoints);
    for (int isaac_idx = 0; isaac_idx < kNumJoints; ++isaac_idx)
    {
      const int pin_idx = idx_isaac_to_pin_[isaac_idx];
      delta_q_isaac[isaac_idx] = (robot_model.q[6 + pin_idx] - default_q_[isaac_idx]) * obs_scale_dof_pos_;
      dof_vel_isaac[isaac_idx] = robot_model.qdot[6 + pin_idx] * obs_scale_dof_vel_;
    }

    Eigen::Vector2d gait_phase(std::sin(2.0 * M_PI * gait_indices_),
                               std::cos(2.0 * M_PI * gait_indices_));

    // obs layout: [ang_vel(3), gravity(3), cmd(3), dof_pos(N), dof_vel(N), actions(N), gait(2)]
    Eigen::VectorXd obs(num_actor_obs_);
    obs.segment(0, 3) = base_ang_vel * obs_scale_ang_vel_;
    obs.segment(3, 3) = projected_gravity;
    obs.segment(6, 3) = command_;
    obs.segment(9, kNumJoints) = delta_q_isaac;
    obs.segment(9 + kNumJoints, kNumJoints) = dof_vel_isaac;
    obs.segment(9 + 2 * kNumJoints, kNumJoints) = actions_; // now correctly action[t-1]
    obs.segment(9 + 3 * kNumJoints, 2) = gait_phase;

    if (node_)
    {
      auto base_ang_vel_msg = std_msgs::msg::Float32MultiArray();
      for (int i = 0; i < 3; ++i)
        base_ang_vel_msg.data.push_back(static_cast<float>(base_ang_vel[i]));
      pub_obs_base_ang_vel_->publish(base_ang_vel_msg);

      auto projected_gravity_msg = std_msgs::msg::Float32MultiArray();
      for (int i = 0; i < 3; ++i)
        projected_gravity_msg.data.push_back(static_cast<float>(projected_gravity[i]));
      pub_obs_projected_gravity_->publish(projected_gravity_msg);

      auto gait_phase_msg = std_msgs::msg::Float32MultiArray();
      for (int i = 0; i < 2; ++i)
        gait_phase_msg.data.push_back(static_cast<float>(gait_phase[i]));
      pub_obs_gait_phase_->publish(gait_phase_msg);

      auto last_action_msg = sensor_msgs::msg::JointState();
      last_action_msg.header.stamp = node_->now();
      last_action_msg.name = isaac_joint_names_;
      for (int i = 0; i < kNumJoints; ++i)
        last_action_msg.position.push_back(actions_[i]);
      pub_obs_last_action_->publish(last_action_msg);
    }

    obs = obs.cwiseMin(obs_clip_).cwiseMax(-obs_clip_);

    std::vector<int64_t> input_node_dims = {batch_size_, num_actor_obs_};
    std::vector<float> input_tensor_values(input_tensor_size_);
    for (int i = 0; i < input_tensor_size_; ++i)
    {
      input_tensor_values[i] = static_cast<float>(obs[i]);
    }

    auto memory_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
        memory_info, input_tensor_values.data(), input_tensor_size_,
        input_node_dims.data(), input_node_dims.size());

    const char *input_names[] = {input_name_.c_str()};
    const char *output_names[] = {output_name_.c_str()};

    auto start = std::chrono::high_resolution_clock::now();
    try
    {
      auto output_tensors = session_.Run(
          Ort::RunOptions{nullptr}, input_names, &input_tensor, 1, output_names, 1);

      float *output_data = output_tensors[0].GetTensorMutableData<float>();
      for (int i = 0; i < kNumJoints; ++i)
      {
        actions_[i] = static_cast<double>(output_data[i]);
      }

      auto end = std::chrono::high_resolution_clock::now();
      double time_ms =
          std::chrono::duration<double, std::milli>(end - start).count();
      spdlog::info("[Inference] Inference time: {:.3f} ms", time_ms);
    }
    catch (const Ort::Exception &e)
    {
      spdlog::error("[Inference] Inference failed: {}", e.what());
    }
    // }

    actions_ = actions_.cwiseMin(action_clip_).cwiseMax(-action_clip_);

    // Reorder from isaac order to pin order for the caller
    Eigen::VectorXd actions_pin(kNumJoints);
    for (int isaac_idx = 0; isaac_idx < kNumJoints; ++isaac_idx)
      actions_pin[idx_isaac_to_pin_[isaac_idx]] = actions_[isaac_idx];

    // spdlog::info("[Inference] Actions (pin order): {}", actions_pin.transpose());
    return actions_pin;
  }

} // namespace robo
