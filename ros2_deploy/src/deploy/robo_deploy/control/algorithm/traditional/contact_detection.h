#ifndef CONTACT_DETECTION_H
#define CONTACT_DETECTION_H

#include <array>
#include <string>

#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

#include "../../robot_model.h"

namespace robo
{

  class ContactDetection
  {
  public:
    ContactDetection();
    ~ContactDetection() = default;

    void Run(RobotModel &robot_model,
             const Eigen::Vector<double, kNumJoints> &tau_command);

    Eigen::Vector3d f_contatc_left() const { return f_contact_left_; }
    Eigen::Vector3d f_contatc_right() const { return f_contact_right_; }
    Eigen::VectorXd f_contact() const;

  private:
    void LoadParameters();

    std::array<std::string, 2> support_frame_names_ = {"foot_l_link", "foot_r_link"};
    Eigen::Vector3d f_contact_left_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d f_contact_right_ = Eigen::Vector3d::Zero();
    Eigen::Vector<double, kNumJoints + 6> residual_;
    Eigen::Vector<double, kNumJoints + 6> residual_integral_;
    Eigen::Vector<double, kNumJoints + 6> residual_alpha_;
    Eigen::Vector<double, kNumJoints + 6> k_vector_;
    Eigen::Matrix<double, kNumJoints + 6, kNumJoints + 6> K_;
    double regularization_ = 1e-6;
    YAML::Node config_;
  };

} // namespace robo

#endif
