#include "rl_gait_mode.h"

namespace robo
{

  RlGaitMode::RlGaitMode()
  {
    LoadParameters();
  }

  RlGaitMode::~RlGaitMode() {}

  void RlGaitMode::LoadParameters()
  {
    std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
    config_ = YAML::LoadFile(workspacePath + "/src/deploy/config/l1/param/inference.yaml");
    action_scale_ = config_["action_scale"].as<double>();
  }

  void RlGaitMode::Initialize(RobotModel &robot_model)
  {
    command_.joint_names = robot_model.joint_names(); // pin order
    command_.Resize(kNumJoints);

    spdlog::info("[RlGaitMode] Initializing RL Gait Mode");
    inference_.Initialize(robot_model);

    // Build default_q_, kp_, kd_ in pin order using ResolveKeyword
    const auto &default_q_node = config_["default_joint_pos"];
    const auto &kp_node = config_["joint_kp"];
    const auto &kd_node = config_["joint_kd"];

    default_q_ = Eigen::VectorXd::Zero(kNumJoints);
    kp_joints_ = Eigen::VectorXd::Zero(kNumJoints);
    kd_joints_ = Eigen::VectorXd::Zero(kNumJoints);

    for (int pin_idx = 0; pin_idx < kNumJoints; ++pin_idx)
    {
      const std::string &name = robot_model.joint_names()[pin_idx];
      default_q_[pin_idx] = default_q_node[ResolveKeyword(name, default_q_node, "default_joint_pos")].as<double>();
      kp_joints_[pin_idx] = kp_node[ResolveKeyword(name, kp_node, "joint_kp")].as<double>();
      kd_joints_[pin_idx] = kd_node[ResolveKeyword(name, kd_node, "joint_kd")].as<double>();
      spdlog::info("[RlGaitMode] Joint {}: default_q = {}, kp = {}, kd = {}", name, default_q_[pin_idx], kp_joints_[pin_idx], kd_joints_[pin_idx]);
    }

    actions_ = Eigen::VectorXd::Zero(kNumJoints);
    actions_scaled_ = Eigen::VectorXd::Zero(kNumJoints);

    pd_controller_joints_ = PdController<Eigen::VectorXd>(kp_joints_, kd_joints_);
  }

  void RlGaitMode::Run(RobotModel &robot_model)
  {
    // actions in pin order
    actions_ = inference_.Update(robot_model);
    actions_scaled_ = actions_ * action_scale_;

    command_.position = default_q_ + actions_scaled_;
    command_.velocity = Eigen::VectorXd::Zero(kNumJoints);

    pd_controller_joints_.set_x_actual(robot_model.q.tail(kNumJoints));
    pd_controller_joints_.set_x_desired(command_.position);
    pd_controller_joints_.set_xdot_actual(robot_model.qdot.tail(kNumJoints));
    pd_controller_joints_.set_xdot_desired(command_.velocity);
    command_.torque = pd_controller_joints_.Update();

    command_.stiffness = kp_joints_;
    command_.damping = kd_joints_;
  }

} // namespace robo
