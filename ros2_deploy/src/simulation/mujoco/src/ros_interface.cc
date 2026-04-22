#include "ros_interface.h"
#include <array>
#include <chrono>
#include <filesystem>
#include <functional>
#include <iostream>
#include <memory>
#include <rclcpp/logging.hpp>
#include <string>

#include "config_loader.h"
#include "rclcpp/rclcpp.hpp"

// Constants
const int kDofFloatingBase = 6;        // Number of DoF for floating base
const int kNumFloatingBaseJoints = 7;  // Number of joints for floating base (quaternion + xyz)
const int kDimQuaternion = 4;          // Dimension of a quaternion

namespace mujoco {

namespace {

void ResizeJointCommand(joint_interfaces::msg::JointCommand& cmd, size_t size) {
  cmd.position.resize(size, 0.0);
  cmd.velocity.resize(size, 0.0);
  cmd.torque.resize(size, 0.0);
  cmd.torque_feedforward.resize(size, 0.0);
  cmd.stiffness.resize(size, 0.0);
  cmd.damping.resize(size, 0.0);
}

}  // namespace

RosInterface::RosInterface(const rclcpp::Node::SharedPtr& node, std::shared_ptr<ConfigLoader> config_loader)
    : node_(node), config_loader_(config_loader), model_(nullptr), data_(nullptr), is_floating_base_(false) {}

RosInterface::~RosInterface() {}

bool RosInterface::Initialize() {
  // Create publishers
  joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      config_loader_->GetJointStateTopic(), 10);

  imu_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(config_loader_->GetImuTopic(), 10);

  // Create subscriber with more compatible QoS settings
  using std::placeholders::_1;

  // 创建更兼容的QoS设置
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

  joint_cmd_sub_ = node_->create_subscription<joint_interfaces::msg::JointCommand>(
      config_loader_->GetJointCommandTopic(), qos, std::bind(&RosInterface::JointCommandCallback, this, _1));

  // Get number of joints from config loader
  num_total_joints_ = config_loader_->GetNumTotalJoints();

  // Initialize commanded values with zeros
  ResizeJointCommand(joint_command_, num_total_joints_);

  RCLCPP_INFO(node_->get_logger(), "MuJoCo ROS interface initialized successfully");
  return true;
}

joint_interfaces::msg::JointCommand RosInterface::GetCommandedSafe() {
  std::lock_guard<std::mutex> lock(mtx_);
  return joint_command_;
}

void RosInterface::JointCommandCallback(const joint_interfaces::msg::JointCommand::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mtx_);

  if (joint_names_.empty() || msg->name.empty()) {
    joint_command_ = *msg;
    ResizeJointCommand(joint_command_, num_total_joints_);
    if (joint_command_.name.empty() && !joint_names_.empty()) {
      joint_command_.name = joint_names_;
    }
    return;
  }

  auto aligned_command = joint_command_;
  aligned_command.header = msg->header;
  aligned_command.name = joint_names_;

  for (size_t input_idx = 0; input_idx < msg->name.size(); ++input_idx) {
    const auto target_it = joint_name_to_index_.find(msg->name[input_idx]);
    if (target_it == joint_name_to_index_.end()) {
      continue;
    }

    const size_t target_idx = target_it->second;
    if (input_idx < msg->position.size()) {
      aligned_command.position[target_idx] = msg->position[input_idx];
    }
    if (input_idx < msg->velocity.size()) {
      aligned_command.velocity[target_idx] = msg->velocity[input_idx];
    }
    if (input_idx < msg->torque.size()) {
      aligned_command.torque[target_idx] = msg->torque[input_idx];
    }
    if (input_idx < msg->torque_feedforward.size()) {
      aligned_command.torque_feedforward[target_idx] = msg->torque_feedforward[input_idx];
    }
    if (input_idx < msg->stiffness.size()) {
      aligned_command.stiffness[target_idx] = msg->stiffness[input_idx];
    }
    if (input_idx < msg->damping.size()) {
      aligned_command.damping[target_idx] = msg->damping[input_idx];
    }
  }

  joint_command_ = std::move(aligned_command);
}

void RosInterface::UpdateSimState(const mjModel* m, mjData* d) {
  // Create messages
  auto joint_state_msg = std::make_unique<sensor_msgs::msg::JointState>();
  auto imu_msg = std::make_unique<sensor_msgs::msg::Imu>();

  // Set timestamp
  joint_state_msg->header.stamp = node_->now();
  imu_msg->header.stamp = node_->now();
  imu_msg->header.frame_id = "imu";

  joint_state_msg->name = joint_names_;
  joint_state_msg->position.resize(joint_names_.size());
  joint_state_msg->velocity.resize(joint_names_.size());
  joint_state_msg->effort.resize(joint_names_.size());

  for (size_t i = 0; i < joint_names_.size(); ++i) {
    joint_state_msg->position[i] = d->qpos[qpos_adr_[i]];
    joint_state_msg->velocity[i] = d->qvel[qvel_adr_[i]];
    joint_state_msg->effort[i] = d->actuator_force[i];
  }

  static const std::array<double, 9> kZeroCovariance = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  imu_msg->orientation_covariance = kZeroCovariance;
  imu_msg->angular_velocity_covariance = kZeroCovariance;
  imu_msg->linear_acceleration_covariance = kZeroCovariance;

  if (imu_quat_adr_ >= 0) {
    imu_msg->orientation.w = d->sensordata[imu_quat_adr_ + 0];
    imu_msg->orientation.x = d->sensordata[imu_quat_adr_ + 1];
    imu_msg->orientation.y = d->sensordata[imu_quat_adr_ + 2];
    imu_msg->orientation.z = d->sensordata[imu_quat_adr_ + 3];
  }

  if (imu_accel_adr_ >= 0) {
    imu_msg->linear_acceleration.x = d->sensordata[imu_accel_adr_ + 0];
    imu_msg->linear_acceleration.y = d->sensordata[imu_accel_adr_ + 1];
    imu_msg->linear_acceleration.z = d->sensordata[imu_accel_adr_ + 2];
  }

  if (imu_gyro_adr_ >= 0) {
    imu_msg->angular_velocity.x = d->sensordata[imu_gyro_adr_ + 0];
    imu_msg->angular_velocity.y = d->sensordata[imu_gyro_adr_ + 1];
    imu_msg->angular_velocity.z = d->sensordata[imu_gyro_adr_ + 2];
  }

  // Publish messages
  joint_state_pub_->publish(std::move(joint_state_msg));
  imu_pub_->publish(std::move(imu_msg));
}

void RosInterface::SetModelAndData(mjModel* model, mjData* data) {
  model_ = model;
  data_ = data;
  joint_names_.clear();
  joint_name_to_index_.clear();
  qpos_adr_.clear();
  qvel_adr_.clear();

  if (!model_) {
    imu_quat_adr_ = -1;
    imu_accel_adr_ = -1;
    imu_gyro_adr_ = -1;
    return;
  }

  joint_names_.reserve(model_->nu);
  qpos_adr_.reserve(model_->nu);
  qvel_adr_.reserve(model_->nu);

  for (int i = 0; i < model_->nu; ++i) {
    const int joint_id = model_->actuator_trnid[i * 2];
    if (joint_id < 0) {
      continue;
    }

    const char* joint_name = mj_id2name(model_, mjOBJ_JOINT, joint_id);
    if (!joint_name) {
      continue;
    }

    joint_names_.emplace_back(joint_name);
    joint_name_to_index_.emplace(joint_name, joint_names_.size() - 1);
    qpos_adr_.push_back(model_->jnt_qposadr[joint_id]);
    qvel_adr_.push_back(model_->jnt_dofadr[joint_id]);
  }

  joint_command_.name = joint_names_;
  ResizeJointCommand(joint_command_, joint_names_.size());

  auto sensor_adr = [this](const char* sensor_name) {
    const int sensor_id = mj_name2id(model_, mjOBJ_SENSOR, sensor_name);
    return sensor_id >= 0 ? model_->sensor_adr[sensor_id] : -1;
  };

  imu_quat_adr_ = sensor_adr("imu_quaternion");
  imu_accel_adr_ = sensor_adr("imu_linear_acceleration");
  imu_gyro_adr_ = sensor_adr("imu_angular_velocity");
}
}  // namespace mujoco
