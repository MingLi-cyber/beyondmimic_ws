#include "damping_mode.h"

#include <sstream>

namespace robo
{

  namespace
  {

    Eigen::VectorXd ComputeJointPdTorque(
        PdController<Eigen::VectorXd> &pd_controller,
        const Eigen::VectorXd &kp,
        const Eigen::VectorXd &q_desired,
        const Eigen::VectorXd &q_actual,
        const Eigen::VectorXd &qdot_desired,
        const Eigen::VectorXd &qdot_actual)
    {
      pd_controller.set_kp(kp);
      pd_controller.set_x_desired(q_desired);
      pd_controller.set_x_actual(q_actual);
      pd_controller.set_xdot_desired(qdot_desired);
      pd_controller.set_xdot_actual(qdot_actual);
      return pd_controller.Update();
    }

  } // namespace

  void DampingMode::LoadParameters(const std::vector<std::string> &joint_names)
  {
    std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
    config_ = YAML::LoadFile(workspacePath +
                             "/src/deploy/robo_deploy/control/mode/mode_parameters.yaml");

    kp_nominal_ = Eigen::VectorXd::Zero(kNumJoints);
    kd_ = Eigen::VectorXd::Zero(kNumJoints);
    tau_ext_threshold_ = Eigen::VectorXd::Zero(kNumJoints);
    tau_ext_threshold_release_ = Eigen::VectorXd::Zero(kNumJoints);

    const auto &kp_node = config_["damping_mode"]["joint_kp"];
    const auto &kd_node = config_["damping_mode"]["joint_kd"];
    const auto &thresh_node = config_["damping_mode"]["tau_ext_threshold"];
    const auto &release_node = config_["damping_mode"]["tau_ext_threshold_release"];

    for (int i = 0; i < kNumJoints; ++i)
    {
      const std::string &name = joint_names[i];
      const std::string key = ResolveKeyword(name, kp_node, "joint_kp");
      kp_nominal_[i] = kp_node[key].as<double>();
      kd_[i] = kd_node[key].as<double>();
      tau_ext_threshold_[i] = thresh_node[key].as<double>();
      tau_ext_threshold_release_[i] = release_node[key].as<double>();
      if (tau_ext_threshold_release_[i] > tau_ext_threshold_[i])
      {
        throw std::runtime_error(
            "[DampingMode] tau_ext_threshold_release must be <= tau_ext_threshold");
      }

      spdlog::info(
          "[DampingMode] joint '{}' -> keyword '{}' kp={} kd={} thr_on={} thr_off={} alpha={}",
          name, key, kp_nominal_[i], kd_[i], tau_ext_threshold_[i],
          tau_ext_threshold_release_[i], tau_ext_lpf_alpha_);
    }
  }

  void DampingMode::Initialize(RobotModel &robot_model)
  {
    LoadParameters(robot_model.joint_names());

    if (!node_)
    {
      node_ = std::make_shared<rclcpp::Node>("damping_mode_debug_node");
      pub_g_joints_ = node_->create_publisher<sensor_msgs::msg::JointState>(
          "/damping_mode/model/G_joints", 10);
    }

    const Eigen::VectorXd q_actual = robot_model.q.segment(6, kNumJoints);
    const Eigen::VectorXd qdot_actual = robot_model.qdot.segment(6, kNumJoints);

    kp_ = kp_nominal_;
    q_home_ = robot_model.initpos;
    q_desired_ = q_actual;
    qdot_desired_ = qdot_actual;
    tau_ext_filtered_ = Eigen::VectorXd::Zero(kNumJoints);
    compliant_flags_.assign(kNumJoints, false);

    planner_ = std::make_unique<JointPlanner>(kNumJoints, robot_model.loop_dt);
    planner_->SetLimits(
        Eigen::VectorXd::Constant(kNumJoints, planner_max_velocity_),
        Eigen::VectorXd::Constant(kNumJoints, planner_max_acceleration_),
        Eigen::VectorXd::Constant(kNumJoints, planner_max_jerk_));
    planner_->Reset(q_actual, qdot_actual, Eigen::VectorXd::Zero(kNumJoints));
    planner_->SetTarget(q_home_);

    pd_controller_ = PdController<Eigen::VectorXd>(kp_, kd_, q_desired_, qdot_desired_);

    command_.joint_names = robot_model.joint_names();
    command_.Resize(kNumJoints);

    spdlog::info(
        "[DampingMode] JointPlanner initialized, moving from current posture to initpos with dt={}",
        robot_model.loop_dt);

    initialized_ = true;
  }

  void DampingMode::Run(RobotModel &robot_model)
  {
    if (!initialized_)
    {
      Initialize(robot_model);
    }

    const Eigen::VectorXd q_actual = robot_model.q.segment(6, kNumJoints);
    const Eigen::VectorXd qdot_actual = robot_model.qdot.segment(6, kNumJoints);

    // Gravity compensation: G has size kNumJoints+6; skip 6 base DOF
    const Eigen::VectorXd G_joints = robot_model.G.segment(6, kNumJoints);

    if (pub_g_joints_)
    {
      sensor_msgs::msg::JointState g_joints_msg;
      g_joints_msg.header.stamp = node_->now();
      g_joints_msg.name = robot_model.joint_names();
      g_joints_msg.effort.reserve(kNumJoints);
      g_joints_msg.position.reserve(kNumJoints);
      for (int i = 0; i < kNumJoints; ++i)
      {
        g_joints_msg.effort.push_back(G_joints[i]);
        g_joints_msg.position.push_back(tau_ext_filtered_[i]);
      }
      pub_g_joints_->publish(g_joints_msg);
    }

    if (planner_ && planner_->active())
    {
      planner_->Update();
      q_desired_ = planner_->state().position;
      qdot_desired_ = Eigen::VectorXd::Zero(kNumJoints); // planner_->state().velocity;
    }
    else
    {
      q_desired_ = q_home_;
      qdot_desired_ = Eigen::VectorXd::Zero(kNumJoints);
    }

    // Use the previous-cycle compliance gains to estimate external torque first.
    const Eigen::VectorXd tau_pd_pre = ComputeJointPdTorque(
        pd_controller_, kp_, q_desired_, q_actual, qdot_desired_, qdot_actual);
    const Eigen::VectorXd tau_cmd_pre = tau_pd_pre + G_joints;

    // Equivalent external torque (model-based disturbance estimate)
    // tau_ext = measured - commanded; outside dead zone implies external contact
    const Eigen::VectorXd tau_ext_raw = robot_model.tau_fb - tau_cmd_pre;
    tau_ext_filtered_ =
        tau_ext_lpf_alpha_ * tau_ext_raw +
        (1.0 - tau_ext_lpf_alpha_) * tau_ext_filtered_;

    for (int i = 0; i < kNumJoints; ++i)
    {
      const bool was_compliant = compliant_flags_[i];
      const double tau_abs = std::abs(tau_ext_filtered_[i]);

      if (!was_compliant && tau_abs >= tau_ext_threshold_[i])
      {
        compliant_flags_[i] = true;
        spdlog::info(
            "[DampingMode] Joint '{}' entered compliant state, tau_ext_filtered={:.3f}, thr_on={:.3f}",
            robot_model.joint_names()[i], tau_ext_filtered_[i],
            tau_ext_threshold_[i]);
      }
      else if (was_compliant && tau_abs <= tau_ext_threshold_release_[i])
      {
        compliant_flags_[i] = false;
        spdlog::info(
            "[DampingMode] Joint '{}' exited compliant state, tau_ext_filtered={:.3f}, thr_off={:.3f}",
            robot_model.joint_names()[i], tau_ext_filtered_[i],
            tau_ext_threshold_release_[i]);
      }

      kp_[i] = compliant_flags_[i] ? 0.0 : kp_nominal_[i];
    }

    // Recompute the final command immediately after updating compliance.
    const Eigen::VectorXd tau_pd = ComputeJointPdTorque(
        pd_controller_, kp_, q_desired_, q_actual, qdot_desired_, qdot_actual);
    const Eigen::VectorXd tau_cmd = tau_pd + G_joints;

    command_.torque = tau_cmd;
    command_.torque_feedforward = G_joints;
    command_.stiffness = kp_;
    command_.damping = kd_;
    command_.position = q_desired_;
    command_.velocity = qdot_desired_;
  }

} // namespace robo
