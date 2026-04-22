#include "platforms/robo/control/mode/jump_mode.h"

namespace robo {
JumpMode::JumpMode() {
  LoadParameters();
  jump_state_ = 0;
  jump_height_ = 0.2;
  jump_start_time_ = 1.0;
  jump_start_velocity_ =
      Eigen::Vector3d(0, 0, std::sqrt(2 * 9.81 * jump_height_));
  q_desired_ = Eigen::Vector<double, kNumJoints>::Zero();
  qdot_desired_ = Eigen::Vector<double, kNumJoints>::Zero();

  pd_joints_ = PdController<Eigen::VectorXd>(kp_joints_, kd_joints_, q_desired_,
                                             qdot_desired_);

  ros_publisher_ = ROS::Publisher::getInstance();
}

JumpMode::~JumpMode() {}

void JumpMode::Run(RobotModel& robot_model) {
  wbc_controller_.active_tasks_ = {
      Task::Contact,
      Task::Wheel,
      Task::BaseRotation,
      Task::BasePosition,
  };

  if (jump_state_ == 0) {  // Squat accumulation phase
    base_height_desired_ = GacMath::CubicPolynomial(
        base_height_start_, base_height_end_, t_, jump_start_time_);

    if (t_ >= jump_start_time_) {
      jump_state_ = 1;
      base_height_desired_ = robot_model.q[2] - 0.1;
    }
  } else if (jump_state_ == 1) {
    jump_vel_des_ = sqrt(2.0 * 9.8 * jump_height_);
    jump_acc_time_ = 2.0 * (0.1) / (jump_vel_des_);
    double base_acc = jump_vel_des_ / jump_acc_time_;
    base_vel_desired_ += base_acc * robot_model.loop_dt;
    base_height_desired_ += base_vel_desired_ * robot_model.loop_dt;

    double base_height_desired_prime = 0.66;

    // LOG(INFO) << "base_height_desired_: " << base_height_desired_;
    // LOG(INFO) << "jump_acc_time_: " << jump_acc_time_;
    // LOG(INFO) << "robot_model.q[2]: " << robot_model.q[2];

    if (t_ >= jump_start_time_ + jump_acc_time_ &&
        robot_model.q[2] >= base_height_desired_prime) {
      jump_state_ = 2;
      q_desired_ = robot_model.q.segment(6, kNumJoints);
      qdot_desired_ = Eigen::Vector<double, kNumJoints>::Zero();
    }
  } else if (jump_state_ == 2) {
    is_wbc_ = false;
    is_pd_ = true;
    if (t_ >= jump_start_time_ + jump_acc_time_ + jump_vel_des_ / 9.81 / 2 &&
        contact_detection_.f_contatc_left()[2] > 200 &&
        contact_detection_.f_contatc_right()[2] > 200) {
      base_height_desired_ = robot_model.q[2] - 0.1;
      lqr_controller_.Initialize(robot_model);
      wbc_controller_.is_set_R_ = true;
      t_pre_ = t_;
      jump_state_ = 3;
    }
  } else if (jump_state_ == 3) {
    is_wbc_ = true;
    is_pd_ = false;
    if (t_ >= t_pre_ + 0.5) {
      jump_state_ = 4;
      base_height_start_ = robot_model.q[2] - 0.1;
      base_height_end_ = 0.62;
      t_pre_ = t_;
    }
  } else if (jump_state_ == 4) {
    base_height_desired_ = GacMath::CubicPolynomial(
        base_height_start_, base_height_end_, t_ - t_pre_, 1);
    if (t_ > t_pre_ + 1) {
      wbc_controller_.is_set_R_ = false;
      robot_model.set_fsm_id(0);
    }
  }

  // LOG(INFO) << "t_: " << t_ << " jump_state_: " << jump_state_;

  // controller
  if (is_wbc_) {
    wbc_controller_.set_weight();
    wbc_controller_.tasks_data_[Task::BasePosition].x_desired[2] =
        base_height_desired_;
    wbc_controller_.Run(robot_model);
    tau_ = wbc_controller_.tau();
    Eigen::Vector2d tau_wheel = lqr_controller_.Run(robot_model);
    tau_[static_cast<int>(Joints::left_wheel_joint)] = tau_wheel[0];
    tau_[static_cast<int>(Joints::right_wheel_joint)] = tau_wheel[1];
  } else if (is_pd_) {
    pd_joints_.set_x_actual(robot_model.q.segment(6, kNumJoints));
    pd_joints_.set_x_desired(q_desired_);
    pd_joints_.set_xdot_actual(robot_model.qdot.segment(6, kNumJoints));
    pd_joints_.set_xdot_desired(qdot_desired_);
    tau_ = pd_joints_.Update();
  }
  contact_detection_.Run(robot_model, tau_);
  t_ += robot_model.loop_dt;
  Publish();
}

void JumpMode::LoadParameters() {
  std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
#if SIM_ENABLE
  config_ = YAML::LoadFile(workspacePath +
                           "/platforms/robo/control/mode/mode_parameters.yaml");
#elif PHYSICS_ENABLE
  config_ = YAML::LoadFile(workspacePath +
                           "/platforms/robo/control/mode/mode_parameters.yaml");
#endif
  kp_joints_ = Eigen::VectorXd::Map(
      config_["jump_mode"]["kp_joints"].as<std::vector<double>>().data(),
      config_["jump_mode"]["kp_joints"].as<std::vector<double>>().size());
  kd_joints_ = Eigen::VectorXd::Map(
      config_["jump_mode"]["kd_joints"].as<std::vector<double>>().data(),
      config_["jump_mode"]["kd_joints"].as<std::vector<double>>().size());
}

void JumpMode::Initialize(RobotModel& robot_model) {
  t_ = 0;
  jump_state_ = 0;
  jump_start_time_ = 1.0;
  jump_start_velocity_ =
      Eigen::Vector3d(0, 0, std::sqrt(2 * 9.81 * jump_height_));
  base_vel_desired_ = 0;
  base_height_start_ = robot_model.q[2] - 0.1;
  base_height_end_ = 0.52;

  is_wbc_ = true;
  is_pd_ = false;

  // base_pos_start_ = robot_model.q.head(3);
  // base_pos_end_ = base_pos_start_;
  // base_pos_end_[2] -= 0.2;
}

void JumpMode::Publish() {
  ros_publisher_->Publish("robo/Fsm/jump_mode/jump_state", jump_state_);
}
}  // namespace robo