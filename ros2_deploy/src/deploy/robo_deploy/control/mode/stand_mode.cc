#include "stand_mode.h"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>

#include <spdlog/spdlog.h>

#include "../../math/math_utils.h"

namespace robo
{

  namespace
  {

    Eigen::VectorXd LoadKeywordVector(const YAML::Node &node,
                                      const std::vector<std::string> &joint_names,
                                      const std::string &field_name)
    {
      Eigen::VectorXd values = Eigen::VectorXd::Zero(joint_names.size());
      for (int i = 0; i < values.size(); ++i)
      {
        const std::string key = ResolveKeyword(joint_names[i], node, field_name);
        values[i] = node[key].as<double>();
      }
      return values;
    }

  } // namespace

  void StandMode::LoadParameters(const std::vector<std::string> &joint_names)
  {
    const std::string workspace_path = std::getenv("PROJECT_ROOT_DIR");
    config_ = YAML::LoadFile(
        workspace_path + "/src/deploy/robo_deploy/control/mode/mode_parameters.yaml");

    const YAML::Node stand_mode_node = config_["stand_mode"];

    posture_kp_ = LoadKeywordVector(stand_mode_node["posture_kp"], joint_names,
                                    "stand_mode.posture_kp");
    posture_kd_ = LoadKeywordVector(stand_mode_node["posture_kd"], joint_names,
                                    "stand_mode.posture_kd");
  }

  void StandMode::Initialize(RobotModel &robot_model)
  {
    LoadParameters(robot_model.joint_names());

    command_.joint_names = robot_model.joint_names();
    command_.Resize(kNumJoints);
    command_.SetZero();

    Eigen::VectorXd q_pin_init = robot_model.q_pin;
    q_pin_init.segment(7, kNumJoints) = robot_model.initpos;

    pinocchio::Data pino_data_init(robot_model.pino_model());
    pinocchio::forwardKinematics(robot_model.pino_model(), pino_data_init, q_pin_init);
    pinocchio::updateFramePlacements(robot_model.pino_model(), pino_data_init);
    pinocchio::centerOfMass(robot_model.pino_model(), pino_data_init, q_pin_init);

    const pinocchio::FrameIndex left_support_frame_id =
        robot_model.GetFrameId(left_support_frame_);
    const pinocchio::FrameIndex right_support_frame_id =
        robot_model.GetFrameId(right_support_frame_);
    const Eigen::Vector3d support_mid_init =
        0.5 * (robot_model.R_HW * pino_data_init.oMf[left_support_frame_id].translation() +
               robot_model.R_HW * pino_data_init.oMf[right_support_frame_id].translation());
    spdlog::info("[StandMode] Left support frame '{}' position in heading at init: [{:.3f}, {:.3f}, {:.3f}]",
                 left_support_frame_, (robot_model.R_HW * pino_data_init.oMf[left_support_frame_id].translation())[0],
                 (robot_model.R_HW * pino_data_init.oMf[left_support_frame_id].translation())[1], (robot_model.R_HW * pino_data_init.oMf[left_support_frame_id].translation())[2]);
    spdlog::info("[StandMode] Right support frame '{}' position in heading at init: [{:.3f}, {:.3f}, {:.3f}]",
                 right_support_frame_, (robot_model.R_HW * pino_data_init.oMf[right_support_frame_id].translation())[0],
                 (robot_model.R_HW * pino_data_init.oMf[right_support_frame_id].translation())[1], (robot_model.R_HW * pino_data_init.oMf[right_support_frame_id].translation())[2]);

    spdlog::info("[StandMode] CoM support mid init in heading: [{:.3f}, {:.3f}, {:.3f}]",
                 support_mid_init[0], support_mid_init[1], support_mid_init[2]);
    initial_com_target_ = robot_model.R_HW * pino_data_init.com[0] - support_mid_init;
    spdlog::info("[StandMode] Pino CoM init in world: [{:.3f}, {:.3f}, {:.3f}]",
                 pino_data_init.com[0][0], pino_data_init.com[0][1], pino_data_init.com[0][2]);
    spdlog::info("[StandMode] Initial CoM target in heading: [{:.3f}, {:.3f}, {:.3f}]",
                 initial_com_target_[0], initial_com_target_[1], initial_com_target_[2]);
    com_target_ = initial_com_target_;
    com_height_default_ = initial_com_target_[2];
    base_rotation_target_ = RotationMatrixToRPY(robot_model.R_HB);
    spdlog::info("[StandMode] Initial base rotation target (RPY): [{:.3f}, {:.3f}, {:.3f}]",
                 base_rotation_target_[0], base_rotation_target_[1], base_rotation_target_[2]);

    tau_wbc_ = Eigen::VectorXd::Zero(kNumJoints);
    f_contact_ = Eigen::VectorXd::Zero(12);

    if (!debug_node_)
    {
      debug_node_ = std::make_shared<rclcpp::Node>("stand_mode_debug_node");
      pub_com_pos_des_ = debug_node_->create_publisher<sensor_msgs::msg::JointState>(
          "/stand_mode/com_position_desired", 10);
      pub_com_pos_act_ = debug_node_->create_publisher<sensor_msgs::msg::JointState>(
          "/stand_mode/com_position_actual", 10);
      pub_base_rot_des_ = debug_node_->create_publisher<sensor_msgs::msg::JointState>(
          "/stand_mode/base_rotation_desired", 10);
      pub_base_rot_act_ = debug_node_->create_publisher<sensor_msgs::msg::JointState>(
          "/stand_mode/base_rotation_actual", 10);
      pub_contact_force_ = debug_node_->create_publisher<sensor_msgs::msg::JointState>(
          "/stand_mode/contact_force", 10);
      pub_tau_wbc_ = debug_node_->create_publisher<sensor_msgs::msg::JointState>(
          "/stand_mode/tau_wbc", 10);
    }

    initialized_ = true;
    spdlog::info("[StandMode] Initialized with support frames '{}' and '{}'.",
                 left_support_frame_, right_support_frame_);
  }

  void StandMode::Run(RobotModel &robot_model)
  {
    if (!initialized_)
    {
      Initialize(robot_model);
    }

    const double dt = robot_model.loop_dt;
    com_target_[0] = initial_com_target_[0];
    com_target_[1] = initial_com_target_[1];
    com_target_[2] += robot_model.joy_cmd().linear_z * dt;

    // com_target_[2] = std::clamp(
    //     com_target_[2],
    //     com_height_default_ - com_height_window_,
    //     com_height_default_ + com_height_window_);

    wbc_controller_.active_tasks_ = {
        Task::DoubleSupportContact,
        Task::CoM,
        Task::BaseRotation,
        Task::JointPosture,
    };

    wbc_controller_.task(Task::CoM).x_desired = com_target_;
    wbc_controller_.task(Task::CoM).xdot_desired = Eigen::Vector3d::Zero();
    wbc_controller_.task(Task::BaseRotation).x_desired = base_rotation_target_;
    wbc_controller_.task(Task::BaseRotation).xdot_desired = Eigen::Vector3d::Zero();

    wbc_controller_.task(Task::JointPosture).kp = posture_kp_;
    wbc_controller_.task(Task::JointPosture).kd = posture_kd_;
    wbc_controller_.task(Task::JointPosture).x_desired = robot_model.initpos;
    wbc_controller_.task(Task::JointPosture).xdot_desired =
        Eigen::VectorXd::Zero(kNumJoints);

    wbc_controller_.Run(robot_model);
    tau_wbc_ = wbc_controller_.tau();
    f_contact_ = wbc_controller_.f_contact();

    command_.SetZero();
    command_.torque = tau_wbc_;
    command_.torque_feedforward = tau_wbc_;

    contact_detection_.Run(robot_model, command_.torque_feedforward);
    PublishDebug(robot_model);
  }

  void StandMode::PublishVector(
      const rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr &publisher,
      const std::vector<std::string> &names,
      const Eigen::VectorXd &values) const
  {
    if (!publisher)
    {
      return;
    }

    sensor_msgs::msg::JointState msg;
    msg.header.stamp = debug_node_->now();
    msg.name = names;
    msg.position.resize(values.size(), 0.0);
    for (int i = 0; i < values.size(); ++i)
    {
      msg.position[i] = values[i];
    }
    publisher->publish(msg);
  }

  void StandMode::PublishDebug(RobotModel &robot_model)
  {
    const TaskData &com_task = wbc_controller_.task(Task::CoM);
    const TaskData &base_rotation_task = wbc_controller_.task(Task::BaseRotation);

    PublishVector(pub_com_pos_des_, {"x", "y", "z"},
                  com_task.x_desired);
    PublishVector(pub_com_pos_act_, {"x", "y", "z"},
                  com_task.x_actual);
    PublishVector(pub_base_rot_des_, {"roll", "pitch", "yaw"},
                  base_rotation_task.x_desired);
    PublishVector(pub_base_rot_act_, {"roll", "pitch", "yaw"},
                  base_rotation_task.x_actual);
    PublishVector(pub_contact_force_,
                  {"left_fx", "left_fy", "left_fz", "left_mx", "left_my", "left_mz",
                   "right_fx", "right_fy", "right_fz", "right_mx", "right_my", "right_mz"},
                  f_contact_);

    if (pub_tau_wbc_)
    {
      sensor_msgs::msg::JointState msg;
      msg.header.stamp = debug_node_->now();
      msg.name = robot_model.joint_names();
      msg.effort.resize(kNumJoints, 0.0);
      for (int i = 0; i < kNumJoints; ++i)
      {
        msg.effort[i] = command_.torque_feedforward[i];
      }
      pub_tau_wbc_->publish(msg);
    }
  }

} // namespace robo
