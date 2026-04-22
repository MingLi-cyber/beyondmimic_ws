#include "src/deploy/robo_deploy/control/mode/foot_gait_mode.h"
#include <chrono>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <random>
#include <sstream>

namespace robo
{
  FootGaitMode::FootGaitMode(RobotModel &robot_model)
  {
    swing_state_ = SwingState::LeftWheel;
    t_ = 0;
    gait_update_timer_ = 0;
    phase_ = 0;
    foot_pos_start_ = Eigen::Vector3d::Zero();
    foot_pos_end_ = Eigen::Vector3d::Zero();
    theta_f_ = 0;
    omega_desired_ = 0;
    v_desired_ = Eigen::Vector3d::Zero();
    f_contact_ = Eigen::Vector<double, 6>::Zero();
    f_contact_estimation_ = Eigen::Vector<double, 6>::Zero();
    foot_pos_start_ = robot_model.GetJointPlacement(PinoJoints::left_wheel_joint);
    tau_ = Eigen::Vector<double, kNumJoints>::Zero();
    pd_controller_redundant_joint_ = PdController<Eigen::VectorXd>(
        Eigen::Vector2d(500, 500), Eigen::Vector2d(5, 5), Eigen::Vector2d::Zero(),
        Eigen::Vector2d::Zero());
    ros_publisher_ = ROS::Publisher::getInstance();

    LoadParameters();
  }

  FootGaitMode::~FootGaitMode() {}

  void FootGaitMode::LoadParameters()
  {
    // Load parameters
    std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
#if SIM_ENABLE
    config_ = YAML::LoadFile(workspacePath +
                             "/platforms/robo/control/mode/mode_parameters.yaml");
#elif PHYSICS_ENABLE
    config_ = YAML::LoadFile(workspacePath +
                             "/platforms/robo/control/mode/mode_parameters.yaml");
#endif
    gait_period_ = config_["foot_gait_mode"]["gait_period"].as<double>();
    gait_period_range_ =
        config_["foot_gait_mode"]["gait_period_range"].as<Eigen::VectorXd>();
    gait_height_ = config_["foot_gait_mode"]["gait_height"].as<double>();
    kp_v_ = Eigen::VectorXd::Map(
        config_["foot_gait_mode"]["kp_v"].as<std::vector<double>>().data(),
        config_["foot_gait_mode"]["kp_v"].as<std::vector<double>>().size());
    kp_omega_ = config_["foot_gait_mode"]["kp_omega"].as<double>();
    x_offset_local_ = config_["foot_gait_mode"]["x_offset_local"].as<double>();
    y_offset_local_ = config_["foot_gait_mode"]["y_offset_local"].as<double>();

    t_swing_ = gait_period_;
    t_stand_ = gait_period_;
  }

  void FootGaitMode::Run(RobotModel &robot_model)
  {
    gait_update_timer_ += robot_model.loop_dt;
    if (gait_update_timer_ >= 2.0)
    {
      gait_update_timer_ = 0;
      if (gait_period_range_.size() >= 2)
      {
        static std::random_device rd;
        static std::mt19937 gen(rd());
        std::uniform_real_distribution<> dis(gait_period_range_[0],
                                             gait_period_range_[1]);
        gait_period_ = dis(gen);
      }
    }

    wbc_controller_.active_tasks_ = {
        Task::SupportWheelContact,
        Task::BasePositionAndRotation,
        Task::SwingWheel,
    };

    phase_ = t_ / gait_period_;
    phase_dot_ = 1.0 / gait_period_;
    phase_ = std::clamp(phase_, 0.0, 1.0);
    double R = 0.0575; // distance between hip and base in world frame
    Eigen::Vector3d x_base = robot_model.q.head(3);
    f_contact_estimation_.setZero();

    /*
      FLest = -pseudoInv_SVD(J_l * dyn_M.inverse() * J_l.transpose()) *
            (J_l * dyn_M.inverse() * (tauAll - dyn_Non) + dJ_l * dq);
    FRest = -pseudoInv_SVD(J_r * dyn_M.inverse() * J_r.transpose()) *
            (J_r * dyn_M.inverse() * (tauAll - dyn_Non) + dJ_r * dq);
    */

    // 步态切换

    if (swing_state_ == SwingState::LeftWheel)
    {
      hip_pos_actual_ =
          robot_model.GetJointPlacement(PinoJoints::left_hip_roll_joint);
      J_swing_wheel_ = robot_model.GetJointJ(PinoJoints::left_wheel_joint);
      Jdot_swing_wheel_ = robot_model.GetJointJdot(PinoJoints::left_wheel_joint);
      J_support_wheel_ = robot_model.GetJointJ(PinoJoints::right_wheel_joint);
      Jdot_support_wheel_ =
          robot_model.GetJointJdot(PinoJoints::right_wheel_joint);
      x_act_wheel_ = robot_model.GetJointPlacement(PinoJoints::left_wheel_joint);
      xdot_act_wheel_ = J_swing_wheel_.topRows(3) * robot_model.qdot;
      theta_0_ = M_PI / 2;
      f_contact_estimation_.head(3) =
          -GacMath::PseudoInverseOptimized(
              J_swing_wheel_.topRows(3) * robot_model.M.inverse() *
              J_swing_wheel_.topRows(3).transpose()) *
          (J_swing_wheel_.topRows(3) * robot_model.M.inverse() *
               (robot_model.S.transpose() * tau_ - robot_model.C -
                robot_model.G) +
           J_swing_wheel_.topRows(3) * robot_model.qdot);
    }
    else if (swing_state_ == SwingState::RightWheel)
    {
      hip_pos_actual_ =
          robot_model.GetJointPlacement(PinoJoints::right_hip_roll_joint);

      J_swing_wheel_ = robot_model.GetJointJ(PinoJoints::right_wheel_joint);
      Jdot_swing_wheel_ = robot_model.GetJointJdot(PinoJoints::right_wheel_joint);
      J_support_wheel_ = robot_model.GetJointJ(PinoJoints::left_wheel_joint);
      Jdot_support_wheel_ =
          robot_model.GetJointJdot(PinoJoints::left_wheel_joint);
      x_act_wheel_ = robot_model.GetJointPlacement(PinoJoints::right_wheel_joint);
      xdot_act_wheel_ = J_swing_wheel_.topRows(3) * robot_model.qdot;
      theta_0_ = -M_PI / 2;

      f_contact_estimation_.tail(3) =
          -GacMath::PseudoInverseOptimized(
              J_swing_wheel_.topRows(3) * robot_model.M.inverse() *
              J_swing_wheel_.topRows(3).transpose()) *
          (J_swing_wheel_.topRows(3) * robot_model.M.inverse() *
               (robot_model.S.transpose() * tau_ - robot_model.C -
                robot_model.G) +
           J_swing_wheel_.topRows(3) * robot_model.qdot);
    }

    // 落足点规划
    v_desired_[0] = robot_model.joy_cmd()->linear_x;
    Eigen::Vector3d k1(1, 0.15, 1);
    foot_pos_end_ =
        hip_pos_actual_ +
        k1.cwiseProduct((1 - phase_) * robot_model.qdot.head(3) * t_swing_) +
        k1.cwiseProduct(0.5 * robot_model.qdot.head(3) * t_stand_) +
        kp_v_.cwiseProduct(robot_model.qdot.head(3) - v_desired_);
    // LOG(INFO) << "foot_pos_end_: " << foot_pos_end_.transpose();

    double yaw = robot_model.q[5];
    // LOG(INFO) << "yaw: " << yaw;
    theta_f_ = yaw + theta_0_ + (1 - phase_) * robot_model.qdot[5] * t_swing_ +
               0.5 * robot_model.qdot[5] * t_stand_ +
               kp_omega_ * (robot_model.qdot[5] - omega_desired_);
    foot_pos_end_[0] += R * (cos(theta_f_) - cos(yaw + theta_0_));
    foot_pos_end_[1] += R * (sin(theta_f_) - sin(yaw + theta_0_));
    foot_pos_end_[2] = 0;

    // LOG(INFO) << "foot_pos_end_: " << foot_pos_end_.transpose();

    // 增加偏置
    double x_offset_world(0), y_offset_world(0);
    if (swing_state_ == SwingState::LeftWheel)
    {
      x_offset_world = cos(yaw) * x_offset_local_ - sin(yaw) * (-y_offset_local_);
      y_offset_world = sin(yaw) * x_offset_local_ + cos(yaw) * (-y_offset_local_);
    }
    else if (swing_state_ == SwingState::RightWheel)
    {
      x_offset_world = cos(yaw) * x_offset_local_ - sin(yaw) * y_offset_local_;
      y_offset_world = sin(yaw) * x_offset_local_ + cos(yaw) * y_offset_local_;
    }
    foot_pos_end_(0) += x_offset_world;
    foot_pos_end_(1) += y_offset_world;
    // LOG(INFO) << "foot_pos_end_: " << foot_pos_end_.transpose();

    Eigen::Vector<double, 6> traj = GacMath::Cycloid(
        foot_pos_start_, foot_pos_end_, gait_height_, phase_, phase_dot_);
    foot_pos_desired_ = traj.head(3);

    // 设置wbc期望
    wbc_controller_.J_support_wheel_ = J_support_wheel_;
    wbc_controller_.Jdot_support_wheel_ = Jdot_support_wheel_;
    wbc_controller_.tasks_data_[Task::SwingWheel].J_task =
        J_swing_wheel_.topRows(3);
    wbc_controller_.tasks_data_[Task::SwingWheel].Jdot_task_times_qdot =
        Jdot_swing_wheel_.topRows(3) * robot_model.qdot;
    wbc_controller_.tasks_data_[Task::SwingWheel].x_desired = foot_pos_desired_;
    wbc_controller_.tasks_data_[Task::SwingWheel].x_actual = x_act_wheel_;
    wbc_controller_.tasks_data_[Task::SwingWheel].xdot_desired = traj.tail(3);
    wbc_controller_.tasks_data_[Task::SwingWheel].xdot_actual = xdot_act_wheel_;
    wbc_controller_.set_hierarchical();
    // wbc_controller_.set_weight();
    wbc_controller_.Run(robot_model);
    tau_ = wbc_controller_.tau();

    // Inverse PD to generate pos_cmd_ for Actuator Net data collection
    // tau = Kp * (pos_cmd - q) - Kd * qdot
    // pos_cmd = q + (tau + Kd * qdot) / Kp
    double virtual_kp = 150.0;
    double virtual_kd = 5.0;
    for (int i = 0; i < kNumJoints; ++i)
    {
      robot_model.pos_cmd_[i] =
          robot_model.q[i + 6] +
          (tau_[i] + virtual_kd * robot_model.qdot[i + 6]) / virtual_kp;
      robot_model.vel_cmd_[i] = 0; // Assume zero velocity command
    }

    f_contact_.setZero();
    if (swing_state_ == SwingState::LeftWheel)
    {
      f_contact_.tail(3) = wbc_controller_.f_contact();
    }
    else if (swing_state_ == SwingState::RightWheel)
    {
      f_contact_.head(3) = wbc_controller_.f_contact();
    }

    // yaw和wheel关节改为pd控制
    pd_controller_redundant_joint_.set_x_actual(Eigen::Vector2d(
        robot_model.q[static_cast<int>(Joints::left_wheel_joint) + 6],
        robot_model.q[static_cast<int>(Joints::right_wheel_joint) + 6]));
    pd_controller_redundant_joint_.set_xdot_actual(Eigen::Vector2d(
        robot_model.qdot[static_cast<int>(Joints::left_wheel_joint) + 6],
        robot_model.qdot[static_cast<int>(Joints::right_wheel_joint) + 6]));
    Eigen::Vector2d tau_redundant = pd_controller_redundant_joint_.Update();
    // Eigen::Vector2d tau_wheel = lqr_controller_.Run(robot_model);
    // tau_[static_cast<int>(Joints::left_hip_yaw_joint)] = tau_redundant[0];
    // tau_[static_cast<int>(Joints::right_hip_yaw_joint)] = tau_redundant[1];

    // if (robot_model.joy_cmd()->linear_x > 0.5 && phase_ > 0.5) {
    //   if (swing_state_ == SwingState::LeftWheel) {
    //     tau_[static_cast<int>(Joints::left_wheel_joint)] = tau_redundant[2];
    //     tau_[static_cast<int>(Joints::right_wheel_joint)] = 0.1;

    //   } else if (swing_state_ == SwingState::RightWheel) {
    //     tau_[static_cast<int>(Joints::left_wheel_joint)] = 0.1;
    //     tau_[static_cast<int>(Joints::right_wheel_joint)] = tau_redundant[3];
    //   }
    // } else {
    //   tau_[static_cast<int>(Joints::left_wheel_joint)] = tau_redundant[2];
    //   tau_[static_cast<int>(Joints::right_wheel_joint)] = tau_redundant[3];
    // }

    t_ += robot_model.loop_dt;

    if (swing_state_ == SwingState::LeftWheel && phase_ >= 0.8 &&
        x_act_wheel_[2] - 0.1 < 0.01 /* && f_contact_estimation_[2] > 130 */)
    {
      t_ = 0;
      swing_state_ = SwingState::RightWheel;
      foot_pos_start_ =
          robot_model.GetJointPlacement(PinoJoints::right_wheel_joint);
    }
    else if (swing_state_ == SwingState::RightWheel && phase_ >= 0.8 &&
             x_act_wheel_[2] - 0.1 <
                 0.01 /* && f_contact_estimation_[5] > 130 */)
    {
      t_ = 0;
      swing_state_ = SwingState::LeftWheel;
      foot_pos_start_ =
          robot_model.GetJointPlacement(PinoJoints::left_wheel_joint);
    }

    Publisher();
    ExportData(robot_model);
  }

  void FootGaitMode::Initialize(RobotModel &robot_model)
  {
    swing_state_ = SwingState::LeftWheel;
    t_ = 0;
    gait_update_timer_ = 0;
    phase_ = 0;
    v_desired_ = Eigen::Vector3d::Zero();
    f_contact_ = Eigen::Vector<double, 6>::Zero();
    f_contact_estimation_ = Eigen::Vector<double, 6>::Zero();
    foot_pos_start_ = robot_model.GetJointPlacement(PinoJoints::left_wheel_joint);

    history_pos_error_.clear();
    history_vel_.clear();
  }

  void FootGaitMode::Publisher()
  {
    ros_publisher_->Publish("robo/Fsm/FootGaitMode/foot_pos_desired",
                            foot_pos_desired_);
    ros_publisher_->Publish("robo/Fsm/FootGaitMode/foot_pos_start",
                            foot_pos_start_);
    ros_publisher_->Publish("robo/Fsm/FootGaitMode/foot_pos_end", foot_pos_end_);
    ros_publisher_->Publish("robo/Fsm/FootGaitMode/swing_state",
                            static_cast<int>(swing_state_));
    ros_publisher_->Publish("robo/Fsm/FootGaitMode/f_contact_estimation_",
                            f_contact_estimation_);
    ros_publisher_->Publish("robo/Fsm/FootGaitMode/phase", phase_);
    ros_publisher_->Publish("robo/Fsm/FootGaitMode/phase_dot_", phase_dot_);

    ros_publisher_->Publish("robo/WBC/f_contact", f_contact_);
  }

  void FootGaitMode::ExportData(RobotModel &robot_model)
  {
    /*
     * @brief Exports historical robot state data for actuator network training.
     *
     * This function collects and saves joint position error history, joint
     * velocity history, and feedback torques to a CSV file. The data is sampled
     * at three time points: current time (t), t - 0.01 seconds, and t - 0.02
     * seconds. The time intervals are dynamically calculated based on
     * robot_model.loop_dt to ensure correct temporal alignment regardless of
     * the control frequency.
     *
     * Exported data structure in CSV:
     * - Output: tau_fb (Feedback torque)
     * - Input 1: pos_err_t, pos_err_tm1, pos_err_tm2 (Position error at t,
     * t-0.01s, t-0.02s)
     * - Input 2: vel_t, vel_tm1, vel_tm2 (Joint velocity at t, t-0.01s, t-0.02s)
     */
    // Update History
    // pos error = actual - pos_cmd (calculated in Run via Inverse PD)

    Eigen::VectorXd current_pos_error =
        robot_model.pos_cmd_ - robot_model.q.segment(6, kNumJoints);

    Eigen::VectorXd current_vel = robot_model.qdot.segment(6, kNumJoints);
    history_pos_error_.push_back(current_pos_error);
    history_vel_.push_back(current_vel);

    // Calculate steps based on control_dt
    // We need to look back 0.01s and 0.02s
    // default control_dt = 0.002
    int steps_10ms = static_cast<int>(std::round(0.01 / robot_model.loop_dt));
    int steps_20ms = static_cast<int>(std::round(0.02 / robot_model.loop_dt));

    // Ensure reasonable minimums
    if (steps_10ms < 1)
      steps_10ms = 1;
    if (steps_20ms < 2)
      steps_20ms = 2;
    if (steps_10ms >= steps_20ms)
      steps_20ms = steps_10ms + 1;

    int required_history_size = steps_20ms + 1;

    // Buffer size management
    if (history_pos_error_.size() > required_history_size)
    {
      history_pos_error_.pop_front();
      history_vel_.pop_front();
    }

    // Only export if we have enough history
    if (history_pos_error_.size() < required_history_size)
    {
      return;
    }

    static std::string csv_filename;

    if (csv_filename.empty())
    {
      auto now = std::chrono::system_clock::now();
      auto in_time_t = std::chrono::system_clock::to_time_t(now);
      std::stringstream ss;
      ss << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S");
      std::string timestamp = ss.str();
      const char *env_p = std::getenv("PROJECT_ROOT_DIR");
      std::string root_dir = (env_p != nullptr) ? env_p : ".";
      csv_filename =
          root_dir + "/outputs/robo/actuator_net_data_" + timestamp + ".csv";
    }

    const std::vector<Joints> target_joints = {
        Joints::left_hip_pitch_joint, Joints::left_hip_roll_joint,
        Joints::left_knee_joint, Joints::right_hip_pitch_joint,
        Joints::right_hip_roll_joint, Joints::right_knee_joint};

    std::ofstream outfile;

    // Open in append mode
    outfile.open(csv_filename, std::ios::app);

    if (!outfile.is_open())
    {
      const char *env_p = std::getenv("PROJECT_ROOT_DIR");
      std::string root_dir = (env_p != nullptr) ? env_p : ".";
      std::string output_path = root_dir + "/outputs/robo";
      std::string cmd = "mkdir -p " + output_path;
      int ret = system(cmd.c_str());
      (void)ret;
      outfile.open(csv_filename, std::ios::app);
    }

    if (outfile.is_open())
    {
      // Check if file is empty to write header
      outfile.seekp(0, std::ios::end);
      if (outfile.tellp() == 0)
      {
        // Header
        // Output: tau_fb
        int idx = 0;
        for (const auto &joint : target_joints)
        {
          // int idx = static_cast<int>(joint) - 6;
          outfile << "tau_fb_" << idx << ",";
          idx++;
        }
        // Input 1: Pos Error History (t, t-0.01, t-0.02)
        idx = 0;
        for (const auto &joint : target_joints)
        {
          // int idx = static_cast<int>(joint) - 6;
          outfile << "pos_err_" << idx << ",";
          idx++;
        }

        // for (const auto& joint : target_joints) {
        //   int idx = static_cast<int>(joint) - 6;
        //   outfile << "pos_err_tm1_" << idx << ",";
        // }

        // for (const auto& joint : target_joints) {
        //   int idx = static_cast<int>(joint) - 6;
        //   outfile << "pos_err_tm2_" << idx << ",";
        // }

        // Input 2: Vel History (t, t-0.01, t-0.02)
        idx = 0;
        for (const auto &joint : target_joints)
        {
          // int idx = static_cast<int>(joint) - 6;
          outfile << "vel_" << idx << ",";
          idx++;
        }
        // for (const auto& joint : target_joints) {
        //   int idx = static_cast<int>(joint) - 6;
        //   outfile << "vel_tm1_" << idx << ",";
        // }
        // for (size_t i = 0; i < target_joints.size(); ++i) {
        //   int idx = static_cast<int>(target_joints[i]) - 6;
        //   outfile << "vel_tm2_" << idx;
        //   if (i < target_joints.size() - 1) outfile << ",";
        // }
        outfile << "\n";
      }

      // Write Data
      // Output: tau_fb
      for (const auto &joint : target_joints)
      {
        int idx = static_cast<int>(joint);
        if (idx >= 0 && idx < kNumJoints)
        {
          outfile << robot_model.tau_fb[idx] << ",";
        }
        else
        {
          outfile << "0,";
        }
      }

      // Input 1: Pos Error History
      // auto write_vec = [&](const Eigen::VectorXd& vec) {
      //   for (const auto& joint : target_joints) {
      //     int idx = static_cast<int>(joint) - 6;
      //     if (idx >= 0 && idx < kNumJoints) {
      //       outfile << vec[idx] << ",";
      //     } else {
      //       outfile << "0,";
      //     }
      //   }
      // };

      // int idx_t = history_pos_error_.size() - 1;
      // int idx_tm1 = idx_t - steps_10ms;
      // int idx_tm2 = idx_t - steps_20ms;

      // // Safety check
      // if (idx_tm1 < 0) idx_tm1 = 0;
      // if (idx_tm2 < 0) idx_tm2 = 0;

      // write_vec(history_pos_error_[idx_t]);    // t
      // write_vec(history_pos_error_[idx_tm1]);  // t-0.01
      // write_vec(history_pos_error_[idx_tm2]);  // t-0.02

      for (const auto &joint : target_joints)
      {
        int idx = static_cast<int>(joint);
        if (idx >= 0 && idx < kNumJoints)
        {
          outfile << current_pos_error[idx] << ",";
        }
        else
        {
          outfile << "0,";
        }
      }

      // Input 2: Vel History
      // write_vec(history_vel_[idx_t]);    // t
      // write_vec(history_vel_[idx_tm1]);  // t-0.01

      // // For the last one
      // const auto& last_vel = history_vel_[idx_tm2];
      // for (size_t i = 0; i < target_joints.size(); ++i) {
      //   int idx = static_cast<int>(target_joints[i]) - 6;
      //   if (idx >= 0 && idx < kNumJoints) {
      //     outfile << last_vel[idx];
      //   } else {
      //     outfile << "0";
      //   }
      //   if (i < target_joints.size() - 1) outfile << ",";
      // }

      for (const auto &joint : target_joints)
      {
        int idx = static_cast<int>(joint);
        if (idx >= 0 && idx < kNumJoints)
        {
          outfile << current_vel[idx] << ",";
        }
        else
        {
          outfile << "0,";
        }
      }

      outfile << "\n";
      outfile.close();
    }
  }

} // namespace robo