#ifndef MPC_H
#define MPC_H

#include <qpOASES.hpp>
#include "double_ring_pid.h"
#include "robot_model.h"

namespace robo
{
  constexpr int kNumState = 13;
  constexpr int kNumInput = 12;
  constexpr int kNumPredictionSteps = 5;

  class Mpc
  {
  public:
    Mpc();
    ~Mpc() {};
    void Run(RobotModel &robot_model);
    Eigen::Vector<double, kNumJoints> tau() { return tau_; }

  private:
    void QpSolver();
    Eigen::MatrixXd MatrixPower(const Eigen::MatrixXd &A, int power);
    Eigen::MatrixXd OmegaToDiffertialEuler(double roll, double pitch, double yaw);

    DoubleRingPID double_ring_controller_;

    Eigen::Matrix3d I_com_;              // inertia matirx at com
    Eigen::Matrix<double, 6, 6> G_com_;  // spatial inertia matrix
    Eigen::Vector<double, 6> screw_com_; // spatial momentum
    Eigen::Vector3d omega_com_;
    Eigen::Vector3d v_com_;
    Eigen::Vector<double, 6> hg_; // spatial momentum
    double mass_;                 // mass
    Eigen::Matrix3d R_omega_euler_;

    Eigen::Matrix<double, kNumState, kNumState> A_temp_;
    Eigen::Matrix<double, kNumState, kNumInput> B_temp_;
    Eigen::Matrix<double, kNumState, kNumState> A_;
    Eigen::Matrix<double, kNumState, kNumInput> B_;
    Eigen::Matrix<double, kNumState, kNumState> A_prime_;
    Eigen::Matrix<double, kNumState, kNumInput> B_prime_;
    Eigen::MatrixXd Aqp_;
    Eigen::MatrixXd Bqp_;
    Eigen::VectorXd X_;
    Eigen::VectorXd U_;
    Eigen::VectorXd E_;
    Eigen::VectorXd D_;

    // qp
    Eigen::MatrixXd Q_;
    Eigen::MatrixXd R_;
    Eigen::MatrixXd H_;
    Eigen::VectorXd g_;
    Eigen::VectorXd solve_;
    Eigen::VectorXd lb_;
    Eigen::VectorXd ub_;

    Eigen::Vector<double, kNumJoints> tau_;

    int prediction_steps_;
  };
} // namespace robo

#endif // MPC_H