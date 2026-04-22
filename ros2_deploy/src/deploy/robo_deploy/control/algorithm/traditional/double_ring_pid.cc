#include "src/deploy/robo_deploy/control/algorithm/traditional/double_ring_pid.h"

namespace robo
{
  DoubleRingPID::DoubleRingPID()
  {
    // Load parameters
#if SIM_ENABLE
    std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
    config_ = YAML::LoadFile(
        workspacePath +
        "/platforms/robo/control/algorithm/traditional/wbc_parameters_sim.yaml");
#elif PHYSICS_ENABLE
    std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
    config_ = YAML::LoadFile(workspacePath +
                             "/platforms/robo/control/algorithm/traditional/"
                             "wbc_parameters_physics.yaml");
#endif

    // Double ring PID
    tau_turn_ = 0;
    theta_actual_ = 0;
    theta_error_last_ = 0;
    v_desired_ = 0;
    v_error_ = 0;
    v_wheel_ = 0;
    theta_integral_ = 0;
    theta_dot_error_now_ = 0;
    theta_dot_error_pre_ = 0;
    wheel_radius_ = 0.175;

    LoadParametes();
  }

  DoubleRingPID::~DoubleRingPID() {}

  void DoubleRingPID::LoadParametes()
  {
    // Double ring PID
    kp_v_ = config_["kp_v"].as<double>();
    ki_v_ = config_["ki_v"].as<double>();
    kp_theta_ = config_["kp_theta"].as<double>();
    kd_theta_ = config_["kd_theta"].as<double>();
    ki_theta_ = config_["ki_theta"].as<double>();
    alpha_ = config_["alpha"].as<double>();
    v_integral_ = config_["v_integral_init"].as<double>();
    theta_offset_ = config_["theta_offset"].as<double>();
  }

  Eigen::Vector<double, 2> DoubleRingPID::Run(RobotModel &robot_model)
  {
    // Joystick control v_desired
    double joystick_forward = robot_model.joy_cmd()->linear_x * 2;
    double delta = joystick_forward - v_desired_;
    if (std::abs(delta) > 0.002)
    {
      v_desired_ += (delta > 0 ? 0.002 : -0.002);
    }
    else
    {
      v_desired_ = joystick_forward;
    }

    // 1. Calculate the theta_actual_ and theta_dot_actual
    Eigen::Vector3d p_W_com = Eigen::Vector3d::Zero();
    Eigen::Vector3d p_W_wheel = Eigen::Vector3d::Zero();
    p_W_com = robot_model.R_HW * robot_model.pino_data().com[0];
    for (PinoJoints joint : wheel_joints)
    {
      p_W_wheel +=
          robot_model.R_HW *
          robot_model.pino_data().oMi[pinocchio::JointIndex(joint)].translation();
    }
    p_W_wheel /= 2;
    Eigen::Vector3d p_com_wheel = p_W_com - p_W_wheel;
    Eigen::Vector3d p_com_wheel_proj(0, p_com_wheel.y(), p_com_wheel.z());
    double p_com_wheel_norm = p_com_wheel.norm();
    double p_com_wheel_proj_norm = p_com_wheel_proj.norm();
    if (p_com_wheel_norm == 0 || p_com_wheel_proj_norm == 0)
    {
      spdlog::error("p_com_wheel is Zero vector!");
    }
    else
    {
      theta_actual_ = std::atan2(p_com_wheel[0], p_com_wheel[2]);
    }
    theta_actual_ = theta_actual_ / M_PI * 180;

    ros_publisher_->Publish("robo/DoubleRingPID/p_W_com", p_W_com);
    ros_publisher_->Publish("robo/DoubleRingPID/p_W_wheel", p_W_wheel);
    ros_publisher_->Publish("robo/DoubleRingPID/p_com_wheel", p_com_wheel);

    // 2. Velocity ring
    Eigen::Vector3d v_base_positon =
        robot_model.R_HW * robot_model.qdot.segment(0, 3);
    Eigen::Vector3d vcom = robot_model.R_HW * robot_model.pino_data().vcom[0];
    v_wheel_ = (robot_model.qdot[int(Joints::left_wheel_joint) + 6] +
                robot_model.qdot[int(Joints::right_wheel_joint) + 6]) /
               2 * wheel_radius_;
    v_error_ = v_desired_ - v_wheel_;
    v_integral_ += v_error_ * 0.005;
    double theta_desired = kp_v_ * v_error_ + ki_v_ * v_integral_ + theta_offset_;

    ros_publisher_->Publish("robo/DoubleRingPID/v_desired", v_desired_);
    ros_publisher_->Publish("robo/DoubleRingPID/v_actual", v_wheel_);
    ros_publisher_->Publish("robo/DoubleRingPID/v_error_", v_error_);
    ros_publisher_->Publish("robo/DoubleRingPID/v_integral_", v_integral_);
    ros_publisher_->Publish("robo/DoubleRingPID/theta_desired", theta_desired);

    // 3. Upright ring
    double theta_error = theta_desired - theta_actual_;
    theta_integral_ += theta_error * 0.005;
    double theta_dot_error = (theta_error - theta_error_last_) / 0.005;
    theta_dot_error_now_ =
        alpha_ * theta_dot_error_pre_ + (1 - alpha_) * theta_dot_error;

    double tau_forward = kp_theta_ * theta_error +
                         kd_theta_ * theta_dot_error_now_ +
                         ki_theta_ * theta_integral_;
    tau_forward = std::clamp(tau_forward, -140.0, 140.0);
    tau_forward = -tau_forward;

    theta_error_last_ = theta_error;
    theta_dot_error_pre_ = theta_dot_error_now_;

    Eigen::Vector<double, 2> tau_wheel = {tau_forward, tau_forward};

    // Joystick control turn
    double joystick_turn = robot_model.joy_cmd()->angular_z * 2;
    double delta_turn = joystick_turn - tau_turn_;
    if (std::abs(delta_turn) > 0.002)
    {
      tau_turn_ += (delta_turn > 0 ? 0.002 : -0.002);
    }
    else
    {
      tau_turn_ = joystick_turn;
    }
    tau_wheel[0] -= tau_turn_ * 4;
    tau_wheel[1] += tau_turn_ * 4;
    // #endif

    ros_publisher_->Publish("robo/DoubleRingPID/theta_actual_", theta_actual_);
    ros_publisher_->Publish("robo/DoubleRingPID/theta_integral_", theta_integral_);
    ros_publisher_->Publish("robo/DoubleRingPID/theta_error", theta_error);
    ros_publisher_->Publish("robo/DoubleRingPID/theta_dot_error", theta_dot_error);
    ros_publisher_->Publish("robo/DoubleRingPID/theta_dot_error_now",
                            theta_dot_error_now_);
    ros_publisher_->Publish("robo/DoubleRingPID/tau_wheel", tau_wheel);
    ros_publisher_->Publish("robo/DoubleRingPID/tau_forward", tau_forward);
    ros_publisher_->Publish("robo/DoubleRingPID/tau_wheel", tau_wheel);

    return tau_wheel;
  }
} // namespace robo
