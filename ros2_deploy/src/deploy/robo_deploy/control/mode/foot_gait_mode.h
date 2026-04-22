#ifndef SLIDING_STEP_MODE_H
#define SLIDING_STEP_MODE_H

#include <yaml-cpp/yaml.h>
#include <deque>

// #include "controller_manager.h"
#include "src/deploy/robo_deploy/math/robo_math.h"
#include "src/deploy/robo_deploy/control/robot_model.h"
#include "src/deploy/robo_deploy/control/algorithm/traditional/wbc_weight.h"

namespace robo
{
  enum class SwingState
  {
    LeftWheel,
    RightWheel,
    None,
  };

  class FootGaitMode
  {
  public:
    FootGaitMode(RobotModel &robot_model);
    FootGaitMode() = default;
    ~FootGaitMode();
    void Run(RobotModel &robot_model);
    void Initialize(RobotModel &robot_model);
    Eigen::Vector<double, kNumJoints> tau() { return tau_; }

  private:
    void LoadParameters();
    void Publisher();
    void ExportData(RobotModel &robot_model);

    SwingState swing_state_;

    double gait_period_, gait_height_;
    Eigen::VectorXd gait_period_range_;
    double gait_update_timer_;
    double t_;
    double phase_, phase_dot_;
    double t_swing_, t_stand_;
    double x_offset_local_, y_offset_local_;
    bool enable_next_step_;
    Eigen::Vector3d foot_pos_desired_;
    Eigen::Vector3d foot_pos_start_, foot_pos_end_;
    Eigen::Vector3d hip_pos_actual_;
    Eigen::Vector3d x_act_wheel_, xdot_act_wheel_;
    Eigen::Matrix<double, 6, kNumJoints + 6> J_support_wheel_, Jdot_support_wheel_;
    Eigen::Matrix<double, 6, kNumJoints + 6> J_swing_wheel_, Jdot_swing_wheel_;
    Eigen::Vector<double, 6> f_contact_, f_contact_estimation_;

    Eigen::Vector3d kp_v_, v_desired_;
    double kp_omega_, theta_0_, theta_f_, omega_desired_;

    WbcWeight wbc_controller_;
    PdController<Eigen::VectorXd> pd_controller_redundant_joint_;
    Lqr lqr_controller_;
    Eigen::Vector<double, kNumJoints> tau_;

    std::deque<Eigen::VectorXd> history_pos_error_;
    std::deque<Eigen::VectorXd> history_vel_;

    YAML::Node config_;
    std::shared_ptr<ROS::Publisher> ros_publisher_;
  };
} // namespace robo

#endif // SLIDING_STEP_MODE_H
