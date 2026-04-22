#include "mpc.h"

#include <spdlog/fmt/ostr.h>
#include <spdlog/spdlog.h>

namespace robo
{
  Mpc::Mpc()
  {
    I_com_ = Eigen::Matrix3d::Zero();
    G_com_ = Eigen::Matrix<double, 6, 6>::Zero();
    screw_com_ = Eigen::Vector<double, 6>::Zero();
    v_com_ = Eigen::Vector3d::Zero();
    omega_com_ = Eigen::Vector3d::Zero();
    hg_ = Eigen::Vector<double, 6>::Zero();
    mass_ = 0;
    prediction_steps_ = 5;
    R_omega_euler_ = Eigen::Matrix3d::Zero();

    A_ = Eigen::Matrix<double, kNumState, kNumState>::Zero();
    B_ = Eigen::Matrix<double, kNumState, kNumInput>::Zero();
    A_temp_ = Eigen::Matrix<double, kNumState, kNumState>::Zero();
    B_temp_ = Eigen::Matrix<double, kNumState, kNumInput>::Zero();
    A_prime_ = Eigen::Matrix<double, kNumState, kNumState>::Zero();
    B_prime_ = Eigen::Matrix<double, kNumState, kNumInput>::Zero();
    Aqp_ = Eigen::MatrixXd::Zero(kNumState * prediction_steps_, kNumState);
    Bqp_ = Eigen::MatrixXd::Zero(kNumState * prediction_steps_,
                                 kNumInput * prediction_steps_);
    E_ = Eigen::VectorXd::Zero(kNumState * prediction_steps_);
    D_ = Eigen::VectorXd::Zero(kNumState * prediction_steps_);

    // qp
    Q_ = Eigen::MatrixXd::Identity(kNumState * prediction_steps_,
                                   kNumState * prediction_steps_);
    R_ = 1e-6 * Eigen::MatrixXd::Identity(kNumInput * prediction_steps_,
                                          kNumInput * prediction_steps_);
    H_ = Eigen::MatrixXd::Zero(kNumInput * prediction_steps_,
                               kNumState * prediction_steps_);
    g_ = Eigen::VectorXd::Zero(kNumInput * prediction_steps_);
    lb_ = Eigen::VectorXd::Zero(kNumInput * prediction_steps_);
    ub_ = Eigen::VectorXd::Zero(kNumInput * prediction_steps_);
  }

  void Mpc::Run(RobotModel &robot_model)
  {
    pinocchio::ccrba(robot_model.pino_model(), robot_model.pino_data(),
                     robot_model.q_pin, robot_model.qdot);

    mass_ = robot_model.pino_data().Ig.mass();
    I_com_ = robot_model.pino_data().Ig.inertia().matrix();
    G_com_.block(0, 0, 3, 3) = mass_ * Eigen::Matrix3d::Identity();
    G_com_.block(3, 3, 3, 3) = robot_model.pino_data().Ig.inertia().matrix();
    hg_ << robot_model.pino_data().hg.linear(),
        robot_model.pino_data().hg.angular();
    screw_com_ = G_com_.inverse() * hg_;
    v_com_ = screw_com_.head(3);
    omega_com_ = screw_com_.tail(3);
    R_omega_euler_ = OmegaToDiffertialEuler(
        robot_model.q[3], robot_model.q[4], robot_model.q[5]);

    Eigen::Vector3d p_com = robot_model.pino_data().com[0];
    Eigen::Vector3d p_fl =
        robot_model.pino_data()
            .oMi[pinocchio::JointIndex(PinoJoints::ANKLE_ROLL_L_J6]
            .translation();
    Eigen::Vector3d p_fr =
        robot_model.pino_data()
            .oMi[pinocchio::JointIndex(PinoJoints::ANKLE_ROLL_R_J6)]
            .translation();
    Eigen::Vector3d r1 = p_fl - p_com;
    Eigen::Vector3d r2 = p_fr - p_com;

    A_.block(0, 6, 3, 3) = R_omega_euler_;
    A_.block(3, 9, 3, 3) = Eigen::Matrix3d::Identity();
    A_.block(9, 12, 3, 1) = Eigen::Vector3d(0, 0, 1);
    A_prime_ = Eigen::Matrix<double, kNumState, kNumState>::Identity() +
               robot_model.loop_dt * A_;

    B_.block(6, 0, 3, 3) = I_com_.inverse() * pinocchio::skew(r1);
    B_.block(6, 3, 3, 3) = I_com_.inverse();
    B_.block(6, 6, 3, 3) = I_com_.inverse() * pinocchio::skew(r2);
    B_.block(6, 9, 3, 3) = I_com_.inverse();
    B_.block(9, 0, 3, 3) = Eigen::Matrix3d::Identity() / mass_;
    B_.block(9, 6, 3, 3) = Eigen::Matrix3d::Identity() / mass_;
    B_prime_ = robot_model.loop_dt * B_;

    for (int i = 0; i < prediction_steps_; i++)
    {
      Aqp_.block(i * kNumState, 0, kNumState, kNumState) =
          MatrixPower(A_prime_, i + 1);
      for (int j = 0; j <= i; j++)
      {
        Bqp_.block(i * kNumState, j * kNumInput, kNumState, kNumInput) =
            MatrixPower(A_prime_, i - j) * B_prime_;
      }
    }
    Eigen::Vector3d theta_dot = Eigen::Vector3d(
        robot_model.qdot[3], robot_model.qdot[4], robot_model.qdot[5]);
    Eigen::Vector3d omega_base = R_omega_euler_.transpose() * theta_dot;
    Eigen::Vector<double, kNumState> X0 =
        Eigen::Vector<double, kNumState>::Zero();
    X0[0] = robot_model.q[3];
    X0[1] = robot_model.q[4];
    X0[2] = robot_model.q[5];
    X0[3] = robot_model.q[0];
    X0[4] = robot_model.q[1];
    X0[5] = robot_model.q[2];
    X0[6] = omega_base[0];
    X0[7] = omega_base[1];
    X0[8] = omega_base[2];
    X0[9] = robot_model.qdot[0];
    X0[10] = robot_model.qdot[1];
    X0[11] = robot_model.qdot[2];
    X0[12] = -9.81;
    // X0[12] = 0;
    for (size_t i = 0; i < kNumPredictionSteps; i++)
    {
      D_[12 + i * kNumState] = -9.81;
    }

    E_ = Aqp_ * X0 - D_;

    for (size_t i = 0; i < kNumPredictionSteps; i++)
    {
      Q_(0 + i * kNumState, 0 + i * kNumState) = 500;
      Q_(1 + i * kNumState, 1 + i * kNumState) = 500;
      Q_(2 + i * kNumState, 2 + i * kNumState) = 500;
      Q_(6 + i * kNumState, 6 + i * kNumState) = 0.2;
      Q_(7 + i * kNumState, 7 + i * kNumState) = 0.2;
      Q_(8 + i * kNumState, 8 + i * kNumState) = 0.2;
      Q_(9 + i * kNumState, 9 + i * kNumState) = 0.2;
      Q_(10 + i * kNumState, 10 + i * kNumState) = 0.2;
      Q_(11 + i * kNumState, 11 + i * kNumState) = 500;
    }

    // qp
    H_ = Bqp_.transpose() * Q_ * Bqp_ + R_;
    g_ = Bqp_.transpose() * Q_ * E_;

    for (int i = 0; i < lb_.size(); i++)
    {
      lb_[i] = -qpOASES::INFTY;
      ub_[i] = qpOASES::INFTY;
    }
    for (size_t i = 0; i < 3; i++)
    {
      lb_[3 + i] = 0;
      ub_[3 + i] = 0;
    }
    for (size_t i = 0; i < 3; i++)
    {
      lb_[9 + i] = 0;
      ub_[9 + i] = 0;
    }

    QpSolver();

    Eigen::Vector<double, kNumInput> U0 = solve_.segment(0, kNumInput);
    Eigen::Vector<double, 6> Fcal_1 = U0.segment(0, 6);
    Eigen::Vector<double, 6> Fcal_2 = U0.segment(6, 6);
    Eigen::Matrix<double, 6, kNumJoints+6> J_wheel_fr =
        Eigen::Matrix<double, 6, kNumJoints+6>::Zero();
    Eigen::Matrix<double, 6, kNumJoints+6> J_wheel_fl =
        Eigen::Matrix<double, 6, kNumJoints+6>::Zero();
    pinocchio::getJointJacobian(
        robot_model.pino_model(), robot_model.pino_data(),
        pinocchio::JointIndex(PinoJoints::left_wheel_joint),
        pinocchio::LOCAL_WORLD_ALIGNED, J_wheel_fl);
    pinocchio::getJointJacobian(
        robot_model.pino_model(), robot_model.pino_data(),
        pinocchio::JointIndex(PinoJoints::right_wheel_joint),
        pinocchio::LOCAL_WORLD_ALIGNED, J_wheel_fr);

    Eigen::Vector<double, kNumJoints+6> tau_c =
        J_wheel_fl.transpose() * Fcal_1 + J_wheel_fr.transpose() * Fcal_2;
    Eigen::Vector<double, kNumJoints+6> tau_all =
        robot_model.C + robot_model.G - tau_c;
    tau_ = robot_model.S_transpose_pinv * tau_all;

    // Test
    if (false)
    {
      Eigen::Vector<double, kNumState> X_dot = B_ * U0 + A_ * X0;
      Eigen::Vector<double, kNumState * kNumPredictionSteps> V =
          Aqp_ * X0 + Bqp_ * solve_ - D_;

      double J =
          (V.transpose() * Q_ * V + solve_.transpose() * R_ * solve_)(0, 0);
      double J_1 = (V.transpose() * Q_ * V)(0, 0);
      Eigen::Vector<double, kNumState * kNumPredictionSteps> J_11 = Aqp_ * X0;
      Eigen::Vector<double, kNumState * kNumPredictionSteps> J_12 = Bqp_ * solve_;
      double J_2 = (solve_.transpose() * R_ * solve_)(0, 0);
      spdlog::info("=====================================");
      spdlog::info("U0:\n{}", fmt::streamed(U0));
      spdlog::info("X_dot:\n{}", fmt::streamed(X_dot));
      spdlog::info("J: {}", J);
      spdlog::info("J_1: {}", J_1);
      spdlog::info("J_2: {}", J_2);
      spdlog::info("Aqp_ * X0 + Bqp_ * solve_:\n{}",
                   fmt::streamed(Aqp_ * X0 + Bqp_ * solve_));
      spdlog::info("A_.row(11) * X0 + B_.row(11) * U0:\n{}",
                   fmt::streamed(A_.row(11) * X0 + B_.row(11) * U0));
      spdlog::info("A_.row(11) * X0:\n{}", fmt::streamed(A_.row(11) * X0));
      spdlog::info("B_.row(11) * U0:\n{}", fmt::streamed(B_.row(11) * U0));
      spdlog::info("solve_.rows(): {}", solve_.rows());
      spdlog::info("solve_.cols(): {}", solve_.cols());
      spdlog::info("tau_c:\n{}", fmt::streamed(tau_c));
      spdlog::info("tau:\n{}", fmt::streamed(tau_));
    }
  }

  void Mpc::QpSolver()
  {
    qpOASES::QProblem qp(kNumInput * prediction_steps_, 0);
    qpOASES::Options options;
    options.setToMPC();
    options.printLevel = qpOASES::PL_LOW;

    qp.setOptions(options);

    qpOASES::int_t nWSR = 1000;
    qpOASES::returnValue qp_returnvalue;
    qp_returnvalue = qp.init(H_.data(), g_.data(), nullptr, lb_.data(),
                             ub_.data(), nullptr, nullptr, nWSR);

    //  Check qp_solver status
    if (true)
    {
      int qp_status = qpOASES::getSimpleStatus(qp_returnvalue, qpOASES::BT_TRUE);
      switch (qp_status)
      {
      case 0:
        spdlog::warn("QP problem solved");
        break;
      case 1:
        spdlog::warn(
            "QP could not be solved within given number of iterations");
        break;
      case -1:
        spdlog::error("QP could not be solved due to an internal error");
        break;
      case -2:
        spdlog::error("QP is infeasible (and thus could not be solved)");
        break;
      case -3:
        spdlog::error("QP is unbounded (and thus could not be solved)");
        break;

      default:
        break;
      }
    }

    qpOASES::real_t xOpt[kNumInput * prediction_steps_];
    qp.getPrimalSolution(xOpt);
    solve_ = Eigen::VectorXd::Map(xOpt, sizeof(xOpt) / sizeof(double));
    Eigen::Vector3d solve_f1 = solve_.segment(0, 3);
    Eigen::Vector3d solve_f2 = solve_.segment(6, 3);
    Eigen::Vector3d solve_torque1 = solve_.segment(3, 3);
    Eigen::Vector3d solve_torque2 = solve_.segment(9, 3);
    // ros_publisher_->Publish("L2C/MPC/solve_f1", solve_f1);
    // ros_publisher_->Publish("L2C/MPC/solve_f2", solve_f2);
    // ros_publisher_->Publish("L2C/MPC/solve_torque1", solve_torque1);
    // ros_publisher_->Publish("L2C/MPC/solve_torque2", solve_torque2);
  };

  Eigen::MatrixXd Mpc::MatrixPower(const Eigen::MatrixXd &A, int power)
  {
    if (power == 0)
    {
      // 返回单位矩阵
      return Eigen::MatrixXd::Identity(A.rows(), A.cols());
    }

    Eigen::MatrixXd result = Eigen::MatrixXd::Identity(A.rows(), A.cols());
    Eigen::MatrixXd base = A;
    int current_power = power;

    while (current_power > 0)
    {
      if (current_power % 2 == 1)
      {
        result = result * base;
      }
      base = base * base; // 平方
      current_power /= 2;
    }

    return result;
  }

  Eigen::MatrixXd Mpc::OmegaToDiffertialEuler(double roll, double pitch,
                                              double yaw)
  {
    Eigen::MatrixXd R = Eigen::MatrixXd::Zero(3, 3);
    R(0, 0) = cos(yaw) / cos(pitch);
    R(0, 1) = sin(yaw) / cos(pitch);
    R(0, 2) = 0;
    R(1, 0) = -sin(yaw);
    R(1, 1) = cos(yaw);
    R(1, 2) = 0;
    R(2, 0) = cos(yaw) * tan(pitch);
    R(2, 1) = sin(yaw) * tan(pitch);
    R(2, 2) = 1;

    return R;
  }
} // namespace robo
