#ifndef DOUBLE_RING_PID_H
#define DOUBLE_RING_PID_H

#include "src/deploy/robo_deploy/control/robot_model.h"

#include <yaml-cpp/yaml.h>
#include <spdlog/spdlog.h>

namespace robo
{
  class DoubleRingPID
  {
  public:
    DoubleRingPID();
    ~DoubleRingPID();
    Eigen::Vector<double, 2> Run(RobotModel &robot_model);

  private:
    void LoadParametes();

    YAML::Node config_;

    // Double ring PID
    double tau_turn_;
    double theta_actual_;
    double theta_error_last_;
    double v_desired_;
    double v_integral_;
    double v_error_;
    double v_wheel_;
    double theta_offset_;
    double theta_integral_;
    double kp_v_;
    double ki_v_;
    double kp_theta_;
    double kd_theta_;
    double ki_theta_;
    double alpha_;
    double wheel_radius_;

    double theta_dot_error_now_;
    double theta_dot_error_pre_;
  };
} // namespace robo

#endif
