#include "joint_planner.h"

#include <spdlog/spdlog.h>

#include <vector>

namespace robo
{

  namespace
  {

    Eigen::VectorXd ToSizedVector(const Eigen::VectorXd &value, int size)
    {
      if (value.size() == 0)
      {
        return Eigen::VectorXd::Zero(size);
      }

      return value;
    }

    std::vector<double> ToStdVector(const Eigen::VectorXd &value)
    {
      return std::vector<double>(value.data(), value.data() + value.size());
    }

    std::vector<double> ToNegativeStdVector(const Eigen::VectorXd &value)
    {
      std::vector<double> output(value.size());
      for (int i = 0; i < value.size(); ++i)
      {
        output[i] = -value[i];
      }

      return output;
    }

    void CopyStdVectorToEigen(const std::vector<double> &position,
                              const std::vector<double> &velocity,
                              const std::vector<double> &acceleration,
                              JointPlannerState &state)
    {
      for (int i = 0; i < state.position.size(); ++i)
      {
        state.position[i] = position[i];
        state.velocity[i] = velocity[i];
        state.acceleration[i] = acceleration[i];
      }
    }

  } // namespace

  JointPlanner::JointPlanner(int num_joints, double control_cycle)
      : num_joints_(num_joints),
        control_cycle_(control_cycle),
        ruckig_(static_cast<size_t>(num_joints), control_cycle),
        input_(static_cast<size_t>(num_joints)),
        output_(static_cast<size_t>(num_joints))
  {
    current_state_.Resize(num_joints_);
    target_state_.Resize(num_joints_);
    max_velocity_ = Eigen::VectorXd::Zero(num_joints_);
    max_acceleration_ = Eigen::VectorXd::Zero(num_joints_);
    max_jerk_ = Eigen::VectorXd::Zero(num_joints_);
    spdlog::info("[JointPlanner] Created planner with {} joints", num_joints_);
  }

  void JointPlanner::SetLimits(const Eigen::VectorXd &max_velocity,
                               const Eigen::VectorXd &max_acceleration,
                               const Eigen::VectorXd &max_jerk)
  {
    max_velocity_ = ToSizedVector(max_velocity, num_joints_);
    max_acceleration_ = ToSizedVector(max_acceleration, num_joints_);
    max_jerk_ = ToSizedVector(max_jerk, num_joints_);
  }

  void JointPlanner::Reset(const Eigen::VectorXd &position,
                           const Eigen::VectorXd &velocity,
                           const Eigen::VectorXd &acceleration)
  {
    current_state_.position = ToSizedVector(position, num_joints_);
    current_state_.velocity = ToSizedVector(velocity, num_joints_);
    current_state_.acceleration = ToSizedVector(acceleration, num_joints_);
    target_state_ = current_state_;

    active_ = false;
    ruckig_.reset();
    output_ = ruckig::OutputParameter<ruckig::DynamicDOFs>(
        static_cast<size_t>(num_joints_));
  }

  void JointPlanner::SetTarget(const Eigen::VectorXd &target_position,
                               const Eigen::VectorXd &target_velocity,
                               const Eigen::VectorXd &target_acceleration,
                               double minimum_duration)
  {
    target_state_.position = ToSizedVector(target_position, num_joints_);
    target_state_.velocity = ToSizedVector(target_velocity, num_joints_);
    target_state_.acceleration = ToSizedVector(target_acceleration, num_joints_);

    input_.current_position = ToStdVector(current_state_.position);
    input_.current_velocity = ToStdVector(current_state_.velocity);
    input_.current_acceleration = ToStdVector(current_state_.acceleration);
    input_.target_position = ToStdVector(target_state_.position);
    input_.target_velocity = ToStdVector(target_state_.velocity);
    input_.target_acceleration = ToStdVector(target_state_.acceleration);
    input_.max_velocity = ToStdVector(max_velocity_);
    input_.max_acceleration = ToStdVector(max_acceleration_);
    input_.max_jerk = ToStdVector(max_jerk_);
    input_.min_velocity = ToNegativeStdVector(max_velocity_);
    input_.min_acceleration = ToNegativeStdVector(max_acceleration_);

    if (minimum_duration > 0.0)
    {
      input_.minimum_duration = minimum_duration;
    }
    else
    {
      input_.minimum_duration.reset();
    }

    ruckig_.reset();
    output_ = ruckig::OutputParameter<ruckig::DynamicDOFs>(
        static_cast<size_t>(num_joints_));
    active_ = true;
  }

  void JointPlanner::Stop(double minimum_duration)
  {
    SetTarget(current_state_.position, Eigen::VectorXd::Zero(num_joints_),
              Eigen::VectorXd::Zero(num_joints_), minimum_duration);
  }

  bool JointPlanner::Update()
  {
    if (!active_)
    {
      return false;
    }

    const ruckig::Result result = ruckig_.update(input_, output_);
    if (result < 0)
    {
      active_ = false;
      spdlog::error("[JointPlanner] Trajectory update failed");
      return false;
    }

    CopyStdVectorToEigen(output_.new_position, output_.new_velocity,
                         output_.new_acceleration, current_state_);
    output_.pass_to_input(input_);

    if (result == ruckig::Result::Finished)
    {
      current_state_ = target_state_;
      active_ = false;
    }

    return true;
  }

} // namespace robo
