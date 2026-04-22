#ifndef STAND_MODE_H
#define STAND_MODE_H

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <yaml-cpp/yaml.h>

#include "../keyword_resolver.h"
#include "../robot_model.h"
#include "../algorithm/traditional/contact_detection.h"
#include "../algorithm/traditional/wbc_weight.h"

namespace robo
{

  class StandMode
  {
  public:
    StandMode() = default;
    ~StandMode() = default;

    void Initialize(RobotModel &robot_model);
    void Run(RobotModel &robot_model);
    const RobotCommand &Command() const { return command_; }

  private:
    void LoadParameters(const std::vector<std::string> &joint_names);
    void PublishDebug(RobotModel &robot_model);
    void PublishVector(
        const rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr &publisher,
        const std::vector<std::string> &names,
        const Eigen::VectorXd &values) const;

    bool initialized_ = false;
    YAML::Node config_;
    RobotCommand command_;

    std::string left_support_frame_ = "foot_l_link";
    std::string right_support_frame_ = "foot_r_link";
    Eigen::VectorXd posture_kp_;
    Eigen::VectorXd posture_kd_;

    Eigen::Vector3d initial_com_target_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d com_target_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d base_rotation_target_ = Eigen::Vector3d::Zero();
    double com_height_default_;
    double com_height_window_ = 0.12;

    Eigen::VectorXd tau_wbc_;
    Eigen::VectorXd f_contact_;

    WbcWeight wbc_controller_;
    ContactDetection contact_detection_;

    rclcpp::Node::SharedPtr debug_node_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_com_pos_des_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_com_pos_act_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_base_rot_des_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_base_rot_act_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_contact_force_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_tau_wbc_;
  };

} // namespace robo

#endif
