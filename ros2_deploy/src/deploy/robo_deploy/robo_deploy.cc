#include <algorithm>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>

#include "control/fsm.h"
#include "control/robot_model.h"
#include "joint_interfaces/msg/joint_command.hpp"

namespace robo
{

  class RoboDeployNode : public rclcpp::Node
  {
  public:
    RoboDeployNode()
        : Node("robo_deploy"),
          robot_model_(),
          fsm_(robot_model_)
    {
      this->declare_parameter<std::string>("runtime_mode", "sim");
      std::string mode_str = this->get_parameter("runtime_mode").as_string();
      if (mode_str == "real")
      {
        robot_model_.SetRuntimeMode(RuntimeMode::REAL);
      }
      else
      {
        robot_model_.SetRuntimeMode(RuntimeMode::SIM);
      }

      joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
          "/hardware/joint_state", 10,
          std::bind(&RoboDeployNode::OnJointState, this, std::placeholders::_1));
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          "/hardware/imu_info", 10,
          std::bind(&RoboDeployNode::OnImu, this, std::placeholders::_1));
      joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
          "/joy", 10,
          std::bind(&RoboDeployNode::OnJoy, this, std::placeholders::_1));
      joint_command_pub_ =
          create_publisher<joint_interfaces::msg::JointCommand>(
              "/hardware/joint_command", 10);
      joint_command_named_pub_ =
          create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
              "/hardware/joint_command_named", 10);

      loop_dt_ = 0.02;
      loop_timer_ = create_wall_timer(
          std::chrono::duration<double>(loop_dt_),
          std::bind(&RoboDeployNode::OnControlTimer, this));
    }

  private:
    void OnJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      latest_joint_state_ = *msg;
    }

    void OnImu(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      latest_imu_ = *msg;
    }

    void OnJoy(const sensor_msgs::msg::Joy::SharedPtr msg)
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      latest_joy_ = *msg;
    }

    void OnControlTimer()
    {
      std::optional<sensor_msgs::msg::JointState> joint_state;
      std::optional<sensor_msgs::msg::Imu> imu;
      std::optional<sensor_msgs::msg::Joy> joy;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        joint_state = latest_joint_state_;
        imu = latest_imu_;
        joy = latest_joy_;
      }

      if (!joint_state.has_value() || !imu.has_value())
      {
        return;
      }

      RobotState robot;
      robot.joints.names = joint_state->name;
      robot.joints.positions.assign(joint_state->position.begin(),
                                    joint_state->position.end());
      robot.joints.velocities.assign(joint_state->velocity.begin(),
                                     joint_state->velocity.end());
      robot.joints.efforts.assign(joint_state->effort.begin(),
                                  joint_state->effort.end());
      robot.imu.orientation = Eigen::Quaterniond(
          imu->orientation.w, imu->orientation.x, imu->orientation.y,
          imu->orientation.z);
      robot.imu.angular_velocity = Eigen::Vector3d(
          imu->angular_velocity.x, imu->angular_velocity.y,
          imu->angular_velocity.z);
      robot.imu.linear_acceleration = Eigen::Vector3d(
          imu->linear_acceleration.x, imu->linear_acceleration.y,
          imu->linear_acceleration.z);
      if (joy.has_value())
      {
        robot.joy_raw.axes = joy->axes;
        robot.joy_raw.buttons = joy->buttons;
      }
      robot.loop_dt = loop_dt_;

      robot_model_.UpdateJointStates(robot);
      robot_model_.UpdateModel();
      fsm_.Run(robot_model_);

      const auto &robot_command = fsm_.Command();

      joint_interfaces::msg::JointCommand command;
      command.header.stamp = now();
      command.name = joint_state->name;

      const std::size_t num_joints = joint_state->name.size();
      command.position.resize(num_joints, 0.0f);
      command.velocity.resize(num_joints, 0.0f);
      command.torque.resize(num_joints, 0.0f);
      command.torque_feedforward.resize(num_joints, 0.0f);
      command.stiffness.resize(num_joints, 0.0f);
      command.damping.resize(num_joints, 0.0f);

      for (int pin_idx = 0; pin_idx < kNumJoints; ++pin_idx)
      {
        const int ros_idx = robot_model_.pin_to_ros(pin_idx);
        if (ros_idx < 0 || ros_idx >= static_cast<int>(num_joints))
        {
          continue;
        }
        command.position[ros_idx] = static_cast<float>(robot_command.position[pin_idx]);
        command.velocity[ros_idx] = static_cast<float>(robot_command.velocity[pin_idx]);
        command.torque[ros_idx] = static_cast<float>(robot_command.torque[pin_idx]);
        command.torque_feedforward[ros_idx] = static_cast<float>(robot_command.torque_feedforward[pin_idx]);
        command.stiffness[ros_idx] = static_cast<float>(robot_command.stiffness[pin_idx]);
        command.damping[ros_idx] = static_cast<float>(robot_command.damping[pin_idx]);
      }

      joint_command_pub_->publish(command);
      PublishJointCommandDebug(command);
    }

    void PublishJointCommandDebug(const joint_interfaces::msg::JointCommand &cmd)
    {
      diagnostic_msgs::msg::DiagnosticArray debug_msg;
      debug_msg.header = cmd.header;

      for (std::size_t i = 0; i < cmd.name.size(); ++i)
      {
        diagnostic_msgs::msg::DiagnosticStatus status;
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.name = cmd.name[i];
        status.message = "joint_command";

        auto add_kv = [&](const std::string &key, float val)
        {
          diagnostic_msgs::msg::KeyValue kv;
          kv.key = key;
          kv.value = std::to_string(val);
          status.values.push_back(kv);
        };

        add_kv("position", cmd.position[i]);
        add_kv("velocity", cmd.velocity[i]);
        add_kv("torque", cmd.torque[i]);
        add_kv("torque_feedforward", cmd.torque_feedforward[i]);
        add_kv("stiffness", cmd.stiffness[i]);
        add_kv("damping", cmd.damping[i]);

        debug_msg.status.push_back(status);
      }

      joint_command_named_pub_->publish(debug_msg);
    }

    RobotModel robot_model_;
    FSM fsm_;

    double loop_dt_;
    std::mutex state_mutex_;
    std::optional<sensor_msgs::msg::JointState> latest_joint_state_;
    std::optional<sensor_msgs::msg::Imu> latest_imu_;
    std::optional<sensor_msgs::msg::Joy> latest_joy_;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
        joint_state_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Publisher<joint_interfaces::msg::JointCommand>::SharedPtr
        joint_command_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
        joint_command_named_pub_;
    rclcpp::TimerBase::SharedPtr loop_timer_;
  };

} // namespace robo

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robo::RoboDeployNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
