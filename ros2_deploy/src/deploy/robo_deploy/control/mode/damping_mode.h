#ifndef DAMPING_MODE_H
#define DAMPING_MODE_H

#include <cstdlib>
#include <memory>
#include <vector>

#include "../keyword_resolver.h"
#include "../robot_model.h"
#include "../algorithm/traditional/pd_controller.h"
#include "../planner/joint_planner.h"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <yaml-cpp/yaml.h>
#include <spdlog/spdlog.h>

namespace robo
{

  class DampingMode
  {
  public:
    void Initialize(RobotModel &robot_model);
    void Run(RobotModel &robot_model);
    const RobotCommand &Command() const { return command_; }

  private:
    void LoadParameters(const std::vector<std::string> &joint_names);

    RobotCommand command_;

    PdController<Eigen::VectorXd> pd_controller_;

    Eigen::VectorXd kp_nominal_;        // per-joint kp from yaml
    Eigen::VectorXd kp_;                // active kp (zeroed per joint when external force detected)
    Eigen::VectorXd kd_;                // per-joint kd from yaml
    Eigen::VectorXd q_home_;            // long-term target posture, loaded from robot_model.initpos
    Eigen::VectorXd q_desired_;         // tracks planner state first, then q_home_
    Eigen::VectorXd qdot_desired_;      // tracks planner velocity first, then zero
    Eigen::VectorXd tau_ext_filtered_;  // filtered external torque estimate
    Eigen::VectorXd tau_ext_threshold_; // per-joint dead zone threshold for tau_ext
    Eigen::VectorXd tau_ext_threshold_release_; // hysteresis release threshold
    std::vector<bool> compliant_flags_;
    double tau_ext_lpf_alpha_ = 0.2;
    double planner_max_velocity_ = 1.0;
    double planner_max_acceleration_ = 2.0;
    double planner_max_jerk_ = 4.0;

    std::unique_ptr<JointPlanner> planner_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_g_joints_;

    bool initialized_ = false;
    YAML::Node config_;
  };

} // namespace robo

#endif
