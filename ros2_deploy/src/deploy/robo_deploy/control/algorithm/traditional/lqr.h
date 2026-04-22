#ifndef LQR_H
#define LQR_H

#include <fstream>

#include "../../robot_model.h"
#include "src/deploy/robo_deploy/control/algorithm/traditional/pd_controller.h"

namespace robo
{

  constexpr int kNumLqrStates = 3;
  constexpr int kNumLqrInputs = 1;

  class Lqr
  {
  public:
    Lqr();
    ~Lqr();
    void Initialize(RobotModel &robot_model);
    Eigen::Vector2d Run(RobotModel &robot_model);
    Eigen::VectorXd SolveDARE(Eigen::MatrixXd A, Eigen::MatrixXd B,
                              Eigen::MatrixXd Q, Eigen::MatrixXd R);
    Eigen::VectorXd SolveDARE(Eigen::MatrixXd A, Eigen::MatrixXd B,
                              Eigen::MatrixXd Q, Eigen::MatrixXd R,
                              Eigen::MatrixXd P_0);
    Eigen::Vector<double, kNumJoints> tau() { return tau_; }
    Eigen::Matrix<double, kNumLqrInputs, kNumLqrStates * 2 + kNumLqrInputs> K()
    {
      return K_;
    }
    double link_length() { return link_length_; }
    void set_link_length(double length) { link_length_ = length; }

    bool is_build_table_;
    bool is_real_time_;

  private:
    void LoadParameters();
    Eigen::MatrixXd DiscretizationA(Eigen::MatrixXd A, double control_dt);
    Eigen::MatrixXd DiscretizationB(Eigen::VectorXd B, double control_dt);
    void Publish();

    Eigen::Matrix<double, kNumLqrStates, kNumLqrStates> A_;
    Eigen::Matrix<double, kNumLqrStates, kNumLqrInputs> B_;
    Eigen::Matrix<double, kNumLqrStates, kNumLqrStates> Q_;
    Eigen::Matrix<double, kNumLqrInputs, kNumLqrInputs> R_;
    Eigen::Matrix<double, kNumLqrStates, kNumLqrStates> Ad_;
    Eigen::Matrix<double, kNumLqrStates, kNumLqrStates * 2 + 1> Ca_;

    Eigen::Matrix<double, kNumLqrStates * 2 + kNumLqrInputs,
                  kNumLqrStates * 2 + kNumLqrInputs>
        Aa_;
    Eigen::Matrix<double, kNumLqrStates * 2 + kNumLqrInputs, kNumLqrInputs> Ba_;
    Eigen::Matrix<double, kNumLqrStates * 2 + kNumLqrInputs,
                  kNumLqrStates * 2 + kNumLqrInputs>
        Qa_;

    Eigen::Matrix<double, kNumLqrStates, kNumLqrStates> P_;
    Eigen::Matrix<double, kNumLqrInputs, kNumLqrStates * 2 + kNumLqrInputs> K_;
    Eigen::Matrix<double, kNumLqrInputs, kNumLqrStates * 2 + kNumLqrInputs>
        K_pre_;
    Eigen::Matrix<double, kNumLqrInputs, 1> u_;
    Eigen::Matrix<double, kNumLqrInputs, 1> delta_u_;

    // States
    double theta_actual_, theta_actual_pre_;
    double x_actual_, x_dot_actual_;
    double theta_dot_actual_, theta_dot_actual_pre_, theta_dot_actual_filter_;
    double alpha_;
    Eigen::Vector<double, kNumLqrStates> x_states_;
    Eigen::Vector<double, kNumLqrStates> x_states_desired_;
    Eigen::Vector<double, kNumLqrStates * 2 + kNumLqrInputs> xa_states_;

    double wheel_radius_;
    double g_;
    double wheel_mass_;
    double link_mass_;
    double link_length_;

    PdController<Eigen::VectorXd> pd_joints_;
    Eigen::Vector<double, kNumJoints> kp_joints_;
    Eigen::Vector<double, kNumJoints> kd_joints_;
    Eigen::Vector<double, kNumJoints> q_desired_;
    Eigen::Vector<double, kNumJoints> q_actual_;
    Eigen::Vector<double, kNumJoints> qdot_desired_;
    Eigen::Vector<double, kNumJoints> qdot_actual_;
    Eigen::Vector<double, kNumJoints> tau_;

    std::vector<double> h_list_;
    std::vector<Eigen::MatrixXd> K_table_;
    Eigen::Vector2d tau_wheel_;

    YAML::Node config_;
  };
} // namespace robo

#endif
