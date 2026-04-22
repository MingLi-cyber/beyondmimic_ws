#include "src/deploy/robo_deploy/control/algorithm/traditional/lqr.h"

#include <spdlog/spdlog.h>

namespace robo
{
  Lqr::Lqr()
  {
    wheel_radius_ = 0.1;
    g_ = 9.81;
    LoadParameters();
    A_ = Eigen::Matrix<double, kNumLqrStates, kNumLqrStates>::Zero();
    B_ = Eigen::Matrix<double, kNumLqrStates, kNumLqrInputs>::Zero();

    P_ = Eigen::Matrix<double, kNumLqrStates, kNumLqrStates>::Identity();
    Ad_ = Eigen::Matrix<double, kNumLqrStates, kNumLqrStates>::Zero();
    Ca_ = Eigen::Matrix<double, kNumLqrStates,
                        kNumLqrStates * 2 + kNumLqrInputs>::Zero();

    Aa_ = Eigen::Matrix<double, kNumLqrStates * 2 + kNumLqrInputs,
                        kNumLqrStates * 2 + kNumLqrInputs>::Zero();
    Ba_ = Eigen::Matrix<double, kNumLqrStates * 2 + kNumLqrInputs,
                        kNumLqrInputs>::Zero();
    K_ = Eigen::Matrix<double, kNumLqrInputs,
                       kNumLqrStates * 2 + kNumLqrInputs>::Zero();
    K_pre_ = Eigen::Matrix<double, kNumLqrInputs,
                           kNumLqrStates * 2 + kNumLqrInputs>::Zero();

    u_ = Eigen::Matrix<double, kNumLqrInputs, 1>::Zero();
    delta_u_ = Eigen::Matrix<double, kNumLqrInputs, 1>::Zero();
    x_states_ = Eigen::Vector<double, kNumLqrStates>::Zero();
    xa_states_ = Eigen::Vector<double, kNumLqrStates * 2 + kNumLqrInputs>::Zero();
    x_states_desired_ = Eigen::Vector<double, kNumLqrStates>::Zero();

    theta_actual_ = 0;
    theta_actual_pre_ = 0;
    q_desired_ = Eigen::Vector<double, kNumJoints>{-0.488, 0, 0.785, 0,
                                                   -0.488, 0, 0.785, 0};
    q_actual_ = Eigen::Vector<double, kNumJoints>::Zero();
    qdot_desired_ = Eigen::Vector<double, kNumJoints>::Zero();
    qdot_actual_ = Eigen::Vector<double, kNumJoints>::Zero();
    tau_ = Eigen::Vector<double, kNumJoints>::Zero();
    pd_joints_ = PdController<Eigen::VectorXd>(kp_joints_, kd_joints_, q_desired_,
                                               qdot_desired_);
    tau_wheel_ = Eigen::Vector2d::Zero();

    is_build_table_ = false;
    is_real_time_ = true;
  }
  Lqr::~Lqr() {}

  void Lqr::LoadParameters()
  {
    std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
#if SIM_ENABLE
    config_ = YAML::LoadFile(
        workspacePath +
        "/src/deploy/robo_deploy/control/algorithm/traditional/wbc_parameters_sim.yaml");
#elif PHYSICS_ENABLE
    config_ = YAML::LoadFile(workspacePath +
                             "/src/deploy/robo_deploy/control/algorithm/traditional/"
                             "wbc_parameters_physics.yaml");
#endif
    Eigen::Vector<double, kNumLqrStates> Q_diag_elements = Eigen::VectorXd::Map(
        config_["Lqr"]["D_diag_elements"].as<std::vector<double>>().data(),
        config_["Lqr"]["D_diag_elements"].as<std::vector<double>>().size());
    Eigen::Vector<double, kNumLqrInputs> R_diag_elements = Eigen::VectorXd::Map(
        config_["Lqr"]["R_diag_elements"].as<std::vector<double>>().data(),
        config_["Lqr"]["R_diag_elements"].as<std::vector<double>>().size());
    Q_ = Q_diag_elements.asDiagonal();
    R_ = R_diag_elements.asDiagonal();

    kp_joints_ = Eigen::VectorXd::Map(
        config_["Lqr"]["kp_joints"].as<std::vector<double>>().data(),
        config_["Lqr"]["kp_joints"].as<std::vector<double>>().size());
    kd_joints_ = Eigen::VectorXd::Map(
        config_["Lqr"]["kd_joints"].as<std::vector<double>>().data(),
        config_["Lqr"]["kd_joints"].as<std::vector<double>>().size());
    alpha_ = config_["Lqr"]["alpha"].as<double>();
    // Load K table
    std::string filename =
        "platforms/robo/control/algorithm/traditional/lqr_table.bin";
    std::ifstream ifs(filename, std::ios::binary);
    if (!ifs)
    {
      std::cerr << "Failed to open file for reading: " << filename << "\n";
      return;
    }
    size_t n = 0, rows = 0, cols = 0;
    ifs.read(reinterpret_cast<char *>(&n), sizeof(size_t));
    ifs.read(reinterpret_cast<char *>(&rows), sizeof(size_t));
    ifs.read(reinterpret_cast<char *>(&cols), sizeof(size_t));
    h_list_.resize(n);
    K_table_.resize(n, Eigen::MatrixXd(rows, cols));
    for (size_t i = 0; i < n; ++i)
    {
      ifs.read(reinterpret_cast<char *>(&h_list_[i]), sizeof(double));
      ifs.read(reinterpret_cast<char *>(K_table_[i].data()),
               sizeof(double) * rows * cols);
    }
    ifs.close();
  }

  void Lqr::Initialize(RobotModel &robot_model)
  {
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
    Eigen::Vector3d p_com_wheel_proj(p_com_wheel.x(), 0, p_com_wheel.z());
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

    theta_actual_pre_ = theta_actual_;
  }

  Eigen::Vector2d Lqr::Run(RobotModel &robot_model)
  {
    wheel_mass_ = 0.846;
    link_mass_ = robot_model.mass - wheel_mass_;

    // 1. Calculate the theta_actual_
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
    Eigen::Vector3d p_com_wheel_proj(p_com_wheel.x(), 0, p_com_wheel.z());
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
    theta_dot_actual_ =
        (theta_actual_ - theta_actual_pre_) / robot_model.loop_dt;
    theta_dot_actual_filter_ =
        alpha_ * theta_actual_pre_ + (1 - alpha_) * theta_dot_actual_;
    theta_actual_pre_ = theta_actual_;
    theta_dot_actual_pre_ = theta_dot_actual_;
    // LOG(INFO) << "theta_actual_: " << theta_actual_;

    if (!is_build_table_)
    {
      link_length_ = p_com_wheel_proj_norm;
    }

    // Update states
    x_states_desired_[2] = robot_model.joy_cmd()->linear_x * 1;

    x_dot_actual_ =
        (robot_model.qdot[static_cast<int>(Joints::ANKLE_ROLL_L_J6) + 6] +
         robot_model.qdot[static_cast<int>(Joints::ANKLE_ROLL_R_J6) + 6]) /
        2 * wheel_radius_;
    x_actual_ += x_dot_actual_ * robot_model.loop_dt;

    x_states_(0) = theta_actual_;
    x_states_(1) = theta_dot_actual_filter_;
    x_states_(2) = x_dot_actual_;

    xa_states_.segment(0, kNumLqrStates) = x_states_;
    xa_states_.segment(kNumLqrStates, kNumLqrStates) = x_states_desired_;
    xa_states_.segment(kNumLqrStates * 2, kNumLqrInputs) = u_;

    // Joints Pdcontroller
    Eigen::Vector<double, kNumJoints> tau_gravity =
        Eigen::Vector<double, kNumJoints>{0.459, -3, -16.4, 0,
                                          0.459, 3, -16.4, 0};
    for (size_t i = 0; i < kNumJoints; i++)
    {
      q_actual_[i] = robot_model.q[i + 6];
      qdot_actual_[i] = robot_model.qdot[i + 6];
    }
    pd_joints_.set_x_actual(q_actual_);
    pd_joints_.set_x_desired(q_desired_);
    pd_joints_.set_xdot_actual(qdot_actual_);
    pd_joints_.set_xdot_desired(qdot_desired_);
    tau_ = tau_gravity + pd_joints_.Update();
    tau_[static_cast<int>(Joints::ANKLE_ROLL_L_J6)] = 0;
    tau_[static_cast<int>(Joints::ANKLE_ROLL_R_J6)] = 0;
    // tau_ = Eigen::Vector<double, kNumJoints>::Zero();

    // ros_publisher_->Publish("robo/Lqr/JointsPd/q_actual_", q_actual_);
    // ros_publisher_->Publish("robo/Lqr/JointsPd/q_desired_", q_desired_);
    // ros_publisher_->Publish("robo/Lqr/JointsPd/qdot_actual_", qdot_actual_);
    // ros_publisher_->Publish("robo/Lqr/JointsPd/qdot_desired_", qdot_desired_);
    // ros_publisher_->Publish("robo/Lqr/JointsPd/q_error", q_desired_ - q_actual_);
    // ros_publisher_->Publish("robo/Lqr/JointsPd/kp_times_q_error",
    //                         kp_joints_.cwiseProduct(q_desired_ - q_actual_));
    // ros_publisher_->Publish(
    //     "robo/Lqr/JointsPd/kd_times_qdot_error",
    //     kd_joints_.cwiseProduct(qdot_desired_ - qdot_actual_));

    if (is_real_time_)
    {
      if (link_length_ <= h_list_.front())
        return K_table_.front();
      if (link_length_ >= h_list_.back())
        return K_table_.back();
      auto it = std::upper_bound(h_list_.begin(), h_list_.end(), link_length_);
      int idx = std::distance(h_list_.begin(), it) - 1;
      double h0 = h_list_[idx];
      double h1 = h_list_[idx + 1];

      const auto &K0 = K_table_[idx];
      const auto &K1 = K_table_[idx + 1];

      double alpha = (link_length_ - h0) / (h1 - h0);
      K_ = (1.0 - alpha) * K0 + alpha * K1;

      delta_u_ = -K_ * xa_states_;
      u_ = u_ + delta_u_;
      tau_wheel_(0) = u_(0) * wheel_radius_ / 2;
      tau_wheel_(1) = u_(0) * wheel_radius_ / 2;
      Publish();

      tau_[static_cast<int>(Joints::ANKLE_ROLL_L_J6)] = tau_wheel_(0);
      tau_[static_cast<int>(Joints::ANKLE_ROLL_R_J6)] = tau_wheel_(1);

      double tau_turn = robot_model.joy_cmd()->angular_z * 1;
      tau_[static_cast<int>(Joints::ANKLE_ROLL_L_J6)] += tau_turn;
      tau_[static_cast<int>(Joints::ANKLE_ROLL_R_J6)] -= tau_turn;

      return tau_wheel_;
    }

    // Concatanate Matrix
    Eigen::Matrix<double, kNumLqrStates, kNumLqrStates> A =
        Eigen::Matrix<double, kNumLqrStates, kNumLqrStates>::Zero();
    Eigen::Matrix<double, kNumLqrStates, kNumLqrInputs> B =
        Eigen::Matrix<double, kNumLqrStates, kNumLqrInputs>::Zero();
    Eigen::Matrix<double, kNumLqrStates, kNumLqrStates> Ad =
        Eigen::Matrix<double, kNumLqrStates, kNumLqrStates>::Zero();

    A(0, 1) = 1;
    A(1, 0) = ((wheel_mass_ + link_mass_) * g_) / (wheel_mass_ * link_length_);
    A(2, 0) = -(link_mass_ * g_) / (wheel_mass_);
    B(1, 0) = -1 / (wheel_mass_ * link_length_);
    B(2, 0) = 1 / (wheel_mass_);
    Ad(0, 1) = 1;

    A_ = DiscretizationA(A, robot_model.loop_dt);
    B_ = DiscretizationB(B, robot_model.loop_dt);
    Ad_ = DiscretizationA(Ad, robot_model.loop_dt);
    Ca_.block(0, 0, kNumLqrStates, kNumLqrStates) =
        Eigen::Matrix<double, kNumLqrStates, kNumLqrStates>::Identity();
    Ca_.block(0, kNumLqrStates, kNumLqrStates, kNumLqrStates) =
        -1 * Eigen::Matrix<double, kNumLqrStates, kNumLqrStates>::Identity();

    Aa_.block(0, 0, kNumLqrStates, kNumLqrStates) = A_;
    Aa_.block(0, kNumLqrStates * 2, kNumLqrStates, kNumLqrInputs) = B_;
    Aa_.block(kNumLqrStates, kNumLqrStates, kNumLqrStates, kNumLqrStates) = Ad_;
    Aa_.block(kNumLqrStates * 2, kNumLqrStates * 2, kNumLqrInputs,
              kNumLqrInputs) =
        Eigen::Matrix<double, kNumLqrInputs, kNumLqrInputs>::Identity();

    Ba_.block(0, 0, kNumLqrStates, kNumLqrInputs) = B_;
    Ba_.block(kNumLqrStates * 2, 0, kNumLqrInputs, kNumLqrInputs) =
        Eigen::Matrix<double, kNumLqrInputs, kNumLqrInputs>::Identity();
    Qa_ = Ca_.transpose() * Q_ * Ca_;
    Eigen::MatrixXd Sa = Ca_.transpose() * P_ * Ca_;

    SolveDARE(Aa_, Ba_, Qa_, R_, Sa);
    delta_u_ = -K_ * xa_states_;
    u_ = u_ + delta_u_;
    // LOG(INFO) << "K_: " << K_;

    // Lqr Wheel control
    tau_[static_cast<int>(Joints::ANKLE_ROLL_L_J6)] = u_(0) * wheel_radius_ / 2;
    tau_[static_cast<int>(Joints::ANKLE_ROLL_R_J6)] = u_(0) * wheel_radius_ / 2;

    // LOG(INFO) << "tau_wheel = " << u_(0) * wheel_radius_ / 2;

    Eigen::Matrix<double, 6, kNumJoints + 6> J_right_wheel =
        Eigen::Matrix<double, 6, kNumJoints + 6>::Zero();
    pinocchio::getJointJacobian(
        robot_model.pino_model(), robot_model.pino_data(),
        pinocchio::JointIndex(PinoJoints::ANKLE_ROLL_R_J6),
        pinocchio::LOCAL_WORLD_ALIGNED, J_right_wheel);

    Eigen::Matrix3d R_WL =
        robot_model.pino_data()
            .oMi[pinocchio::JointIndex(PinoJoints::ANKLE_ROLL_R_J6)]
            .rotation();

    Eigen::Vector2d tau_wheel(tau_[static_cast<int>(Joints::ANKLE_ROLL_L_J6)],
                              tau_[static_cast<int>(Joints::ANKLE_ROLL_R_J6)]);
    Publish();

    return tau_wheel;
  }

  Eigen::VectorXd Lqr::SolveDARE(Eigen::MatrixXd A, Eigen::MatrixXd B,
                                 Eigen::MatrixXd Q, Eigen::MatrixXd R)
  {
    int n = A.rows();
    P_ = Eigen::MatrixXd::Identity(n, n);
    Eigen::RowVectorXd K = Eigen::RowVectorXd::Zero(n);
    double tolerance = 1e-6;
    double error = 1e10;

    while (error > tolerance)
    {
      K_ = (R + B.transpose() * P_ * B).inverse() * B.transpose() * P_ * A;
      P_ = A.transpose() * P_ * A - A.transpose() * P_ * B * K_ + Q;
      error = std::abs((K_ - K_pre_).maxCoeff());
      K_pre_ = K_;
    }

    return K_;
  }

  Eigen::VectorXd Lqr::SolveDARE(Eigen::MatrixXd A, Eigen::MatrixXd B,
                                 Eigen::MatrixXd Q, Eigen::MatrixXd R,
                                 Eigen::MatrixXd P_0)
  {
    Eigen::MatrixXd P = P_0;
    Eigen::RowVectorXd K = Eigen::RowVectorXd::Zero(A.rows());
    double tolerance = 1e-6;
    double error = 1e10;
    int index = 0;

    while (error > tolerance)
    {
      K_ = (R + B.transpose() * P * B).inverse() * B.transpose() * P * A;
      P = A.transpose() * P * A - A.transpose() * P * B * K_ + Q;
      error = std::abs((K_ - K_pre_).maxCoeff());
      K_pre_ = K_;
      index++;
    }
    // LOG(INFO) << "LQR Iteration: " << index;
    // ros_publisher_->Publish("robo/LQR/iteration", index);
    return K_;
  }

  Eigen::MatrixXd Lqr::DiscretizationA(Eigen::MatrixXd A, double control_dt)
  {
    Eigen::MatrixXd A_discrete = Eigen::MatrixXd::Zero(A.rows(), A.cols());
    A_discrete = A * control_dt + Eigen::MatrixXd::Identity(A.rows(), A.cols());

    return A_discrete;
  }

  Eigen::MatrixXd Lqr::DiscretizationB(Eigen::VectorXd B, double control_dt)
  {
    Eigen::MatrixXd B_discrete = Eigen::MatrixXd::Zero(B.rows(), B.cols());
    B_discrete = B * control_dt;

    return B_discrete;
  }

  void Lqr::Publish()
  {
    // ros_publisher_->Publish("robo/Lqr/theta_actual", theta_actual_);
    // ros_publisher_->Publish("robo/Lqr/link_length", link_length_);
    // ros_publisher_->Publish("robo/Lqr/x_states", x_states_);
    // ros_publisher_->Publish("robo/Lqr/x_states_desired", x_states_desired_);
    // ros_publisher_->Publish("robo/Lqr/xa_states", xa_states_);
    // Eigen::VectorXd K = K_.transpose();
    // ros_publisher_->Publish("robo/Lqr/K", K);
    // ros_publisher_->Publish("robo/Lqr/delta_u", delta_u_[0]);
    // ros_publisher_->Publish("robo/Lqr/u", u_[0]);

    // LOG(INFO) << "======================================";

    // LOG(INFO) << "x_states_: \n" << x_states_;
    // LOG(INFO) << "x_states_desired_: \n" << x_states_desired_;
    // LOG(INFO) << "xa_states_: \n" << xa_states_;
    // LOG(INFO) << "wheel_mass_: \n" << wheel_mass_;
    // LOG(INFO) << "link_mass_: \n" << link_mass_;
    // LOG(INFO) << "link_length_: \n" << link_length_;

    // LOG(INFO) << "A_: \n" << A_;
    // LOG(INFO) << "B_: \n" << B_;
    // LOG(INFO) << "Ad_: \n" << Ad_;
    // LOG(INFO) << "Aa_: \n" << Aa_;
    // LOG(INFO) << "Ba_: \n" << Ba_;
    // LOG(INFO) << "Qa_: \n" << Qa_;
    // LOG(INFO) << "R_: \n" << R_;
    // LOG(INFO) << "K: \n" << K;
    // LOG(INFO) << "delta_u_: " << delta_u_;
    // LOG(INFO) << "u_: " << u_;
  }
} // namespace robo
