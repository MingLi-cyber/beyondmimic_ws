#ifndef RL_GAIT_MODE_H
#define RL_GAIT_MODE_H

#include "../robot_model.h"
#include "../keyword_resolver.h"
#include "../algorithm/traditional/pd_controller.h"
#include "../algorithm/reinforcement_learning/inference.h"

#include <yaml-cpp/yaml.h>

namespace robo
{
  class RlGaitMode
  {
  public:
    RlGaitMode();
    ~RlGaitMode();

    void Initialize(RobotModel &robot_model);
    void Run(RobotModel &robot_model);
    const RobotCommand &Command() const { return command_; }

  private:
    void LoadParameters();

    // Inference
    Inference inference_;
    Eigen::VectorXd actions_;        // pin order, returned by inference_.Update()
    Eigen::VectorXd actions_scaled_; // pin order

    // Control — all in pin order, loaded from inference.yaml via ResolveKeyword
    RobotCommand command_;
    Eigen::VectorXd default_q_;
    Eigen::VectorXd kp_joints_;
    Eigen::VectorXd kd_joints_;
    double action_scale_;

    PdController<Eigen::VectorXd> pd_controller_joints_;

    YAML::Node config_;
  };
} // namespace robo

#endif // RL_GAIT_MODE_H
