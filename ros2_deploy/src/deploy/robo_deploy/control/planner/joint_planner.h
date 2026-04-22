#ifndef JOINT_PLANNER_H
#define JOINT_PLANNER_H

#include <Eigen/Dense>
#include <ruckig/ruckig.hpp>

namespace robo
{

  struct JointPlannerState
  {
    Eigen::VectorXd position;
    Eigen::VectorXd velocity;
    Eigen::VectorXd acceleration;

    void Resize(int num_joints)
    {
      position = Eigen::VectorXd::Zero(num_joints);
      velocity = Eigen::VectorXd::Zero(num_joints);
      acceleration = Eigen::VectorXd::Zero(num_joints);
    }
  };

  class JointPlanner
  {
  public:
    explicit JointPlanner(int num_joints, double control_cycle = 0.001);
    ~JointPlanner() = default;

    void SetLimits(const Eigen::VectorXd &max_velocity,
                   const Eigen::VectorXd &max_acceleration,
                   const Eigen::VectorXd &max_jerk);
    void Reset(const Eigen::VectorXd &position,
               const Eigen::VectorXd &velocity = Eigen::VectorXd(),
               const Eigen::VectorXd &acceleration = Eigen::VectorXd());
    void SetTarget(const Eigen::VectorXd &target_position,
                   const Eigen::VectorXd &target_velocity = Eigen::VectorXd(),
                   const Eigen::VectorXd &target_acceleration = Eigen::VectorXd(),
                   double minimum_duration = 0.0);
    void Stop(double minimum_duration = 0.0);
    bool Update();

    const JointPlannerState &state() const{ return current_state_; };
    bool active() const{ return active_; };

  private:
    int num_joints_;
    double control_cycle_;
    ruckig::Ruckig<ruckig::DynamicDOFs> ruckig_;
    ruckig::InputParameter<ruckig::DynamicDOFs> input_;
    ruckig::OutputParameter<ruckig::DynamicDOFs> output_;

    JointPlannerState current_state_;
    JointPlannerState target_state_;
    Eigen::VectorXd max_velocity_;
    Eigen::VectorXd max_acceleration_;
    Eigen::VectorXd max_jerk_;

    bool active_ = false;
  };

} // namespace robo

#endif
