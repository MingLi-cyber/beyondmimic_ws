#ifndef JUMP_MODE_H
#define JUMP_MODE_H

#include "math/gac_math.h"
#include "platforms/robo/control/algorithm/traditional/lqr.h"
#include "platforms/robo/control/algorithm/traditional/pd_controller.h"
#include "platforms/robo/control/algorithm/traditional/wbc_weight.h"

namespace robo {
class JumpMode {
 public:
  JumpMode();
  ~JumpMode();
  void Run(RobotModel& robot_model);
  void Initialize(RobotModel& robot_model);
  Eigen::Vector<double, kNumJoints> tau() { return tau_; }

 private:
  void LoadParameters();
  void Publish();

  bool is_wbc_, is_pd_;
  double t_, t_pre_;
  double jump_state_, jump_height_, jump_start_time_, jump_acc_time_,
      jump_vel_des_;
  double base_height_desired_, base_height_start_, base_height_end_;
  double base_vel_desired_;
  Eigen::Vector3d jump_start_velocity_;
  Eigen::Vector3d base_pos_start_, base_pos_end_, base_pos_desired_;
  Eigen::Vector<double, kNumJoints> tau_;
  Eigen::Vector<double, kNumJoints> kp_joints_, kd_joints_, q_desired_,
      qdot_desired_;
  YAML::Node config_;

  WbcWeight wbc_controller_;
  Lqr lqr_controller_;
  ContactDetection contact_detection_;
  PdController<Eigen::VectorXd> pd_joints_;
  std::shared_ptr<ROS::Publisher> ros_publisher_;
};
}  // namespace robo

#endif