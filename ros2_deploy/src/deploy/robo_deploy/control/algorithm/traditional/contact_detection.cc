#include "contact_detection.h"

#include <cstdlib>

#include <spdlog/spdlog.h>

namespace robo
{

  ContactDetection::ContactDetection()
  {
    LoadParameters();
    residual_.setZero();
    residual_integral_.setZero();
    residual_alpha_.setZero();
    K_ = k_vector_.asDiagonal();
  }

  Eigen::VectorXd ContactDetection::f_contact() const
  {
    Eigen::VectorXd forces(6);
    forces.head(3) = f_contact_left_;
    forces.tail(3) = f_contact_right_;
    return forces;
  }

  void ContactDetection::LoadParameters()
  {
    const std::string workspace_path = std::getenv("PROJECT_ROOT_DIR");
    const bool sim_enabled = std::string(std::getenv("SIM_ENABLE")) == "true";

    const std::string config_path =
        workspace_path +
        (sim_enabled
             ? "/src/deploy/robo_deploy/control/algorithm/traditional/wbc_parameters_sim.yaml"
             : "/src/deploy/robo_deploy/control/algorithm/traditional/wbc_parameters_physics.yaml");

    config_ = YAML::LoadFile(config_path);

    k_vector_ = Eigen::VectorXd::Map(
        config_["ContactDection"]["k_vector"].as<std::vector<double>>().data(),
        config_["ContactDection"]["k_vector"].as<std::vector<double>>().size());
    regularization_ = config_["contact_detection"]["regularization"].as<double>();
  }

  void ContactDetection::Run(RobotModel &robot_model,
                             const Eigen::Vector<double, kNumJoints> &tau_command)
  {
    residual_alpha_ = robot_model.G - robot_model.pino_data().C.transpose() * robot_model.qdot;
    residual_integral_ +=
        (residual_alpha_ - robot_model.S.transpose() * tau_command - residual_) *
        robot_model.loop_dt;
    residual_ = K_ * (residual_integral_ + robot_model.M * robot_model.qdot);

    Eigen::MatrixXd Jc = Eigen::MatrixXd::Zero(6, kNumJoints + 6);
    Jc.topRows(3) =
        robot_model.R_HW * robot_model.GetFrameJ(support_frame_names_[0]).topRows(3);
    Jc.bottomRows(3) =
        robot_model.R_HW * robot_model.GetFrameJ(support_frame_names_[1]).topRows(3);

    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(kNumJoints + 9, 6);
    Eigen::VectorXd b = Eigen::VectorXd::Zero(kNumJoints + 9);
    A.topRows(kNumJoints + 6) = Jc.transpose();
    A.bottomRows(3) << Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity();
    b.head(kNumJoints + 6) = residual_;
    b.tail(3) = robot_model.mass *
                (robot_model.qddot.head(3) - Eigen::Vector3d(0.0, 0.0, -9.81));

    const Eigen::MatrixXd lhs =
        A.transpose() * A + regularization_ * Eigen::MatrixXd::Identity(6, 6);
    const Eigen::VectorXd rhs = A.transpose() * b;
    Eigen::VectorXd solve = lhs.ldlt().solve(rhs);

    solve[2] = std::clamp(solve[2], 0.0, 1000.0);
    solve[5] = std::clamp(solve[5], 0.0, 1000.0);

    f_contact_left_ = solve.head(3);
    f_contact_right_ = solve.tail(3);
  }

} // namespace robo
