#include "src/deploy/robo_deploy/control/planner/joint_planner.h"

#include <Eigen/Dense>
#include <spdlog/spdlog.h>

#include <cmath>
#include <sstream>
#include <string>

using namespace robo;

void PrintState(const std::string &label, const JointPlannerState &state)
{
  std::ostringstream position_stream;
  std::ostringstream velocity_stream;
  std::ostringstream acceleration_stream;
  position_stream << state.position.transpose();
  velocity_stream << state.velocity.transpose();
  acceleration_stream << state.acceleration.transpose();

  spdlog::info("[{}] pos=[{}] vel=[{}] acc=[{}]",
               label,
               position_stream.str(),
               velocity_stream.str(),
               acceleration_stream.str());
}

bool TestBasicPlanning()
{
  spdlog::info("Running TestBasicPlanning...");
  constexpr int kNumJoints = 2;
  constexpr double kControlCycle = 0.001;
  JointPlanner planner(kNumJoints, kControlCycle);

  Eigen::VectorXd max_vel(kNumJoints);
  max_vel << 2.0, 2.0;
  Eigen::VectorXd max_acc(kNumJoints);
  max_acc << 5.0, 5.0;
  Eigen::VectorXd max_jerk(kNumJoints);
  max_jerk << 50.0, 50.0;
  planner.SetLimits(max_vel, max_acc, max_jerk);

  planner.Reset(Eigen::VectorXd::Zero(kNumJoints));

  Eigen::VectorXd target_pos(kNumJoints);
  target_pos << 1.0, -0.5;
  planner.SetTarget(target_pos);

  int step = 0;
  bool moved = false;
  while (planner.active())
  {
    planner.Update();
    ++step;
    moved = moved || planner.state().position.norm() > 1e-6;

    if (step == 1 || step % 200 == 0)
    {
      PrintState("BasicPlanning t=" + std::to_string(step * kControlCycle),
                 planner.state());
    }

    if (step > 5000)
    {
      spdlog::error("Planning timeout!");
      return false;
    }
  }

  if (!moved)
  {
    spdlog::error("Planner never moved toward target!");
    return false;
  }

  if ((planner.state().position - target_pos).norm() > 1e-4)
  {
    spdlog::error("Target position not reached!");
    return false;
  }
  if (planner.state().velocity.norm() > 1e-6)
  {
    spdlog::error("Final velocity is not zero!");
    return false;
  }
  if (planner.state().acceleration.norm() > 1e-6)
  {
    spdlog::error("Final acceleration is not zero!");
    return false;
  }

  spdlog::info("TestBasicPlanning passed!");
  return true;
}

bool TestStop()
{
  spdlog::info("Running TestStop...");
  constexpr double kControlCycle = 0.01;
  JointPlanner planner(1, kControlCycle);

  Eigen::VectorXd max_v(1);
  max_v << 1.0;
  Eigen::VectorXd max_a(1);
  max_a << 1.0;
  Eigen::VectorXd max_j(1);
  max_j << 10.0;
  planner.SetLimits(max_v, max_a, max_j);
  planner.Reset(Eigen::VectorXd::Zero(1));

  planner.SetTarget(Eigen::VectorXd::Constant(1, 5.0));

  for (int i = 0; i < 50; ++i)
  {
    planner.Update();
  }

  const double velocity_before_stop = planner.state().velocity[0];
  PrintState("Stop before braking", planner.state());
  spdlog::info("Intermediate velocity before stop: {:.4f}", velocity_before_stop);
  if (std::abs(velocity_before_stop) < 1e-4)
  {
    spdlog::error("Planner did not build up motion before stop!");
    return false;
  }

  planner.Stop(0.5);
  int stop_steps = 0;
  while (planner.active())
  {
    planner.Update();
    ++stop_steps;
    if (stop_steps == 1 || stop_steps % 20 == 0)
    {
      PrintState("Stop t=" + std::to_string(stop_steps * kControlCycle),
                 planner.state());
    }
    if (stop_steps > 1000)
    {
      spdlog::error("Stop timeout!");
      return false;
    }
  }

  spdlog::info("Final position after stop: {:.4f}", planner.state().position[0]);
  if (std::abs(planner.state().velocity[0]) > 1e-6)
  {
    spdlog::error("Stop did not result in zero velocity!");
    return false;
  }
  if (std::abs(planner.state().acceleration[0]) > 1e-6)
  {
    spdlog::error("Stop did not result in zero acceleration!");
    return false;
  }

  spdlog::info("TestStop passed!");
  return true;
}

int main()
{
  spdlog::set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] %v");

  bool all_passed = true;
  all_passed &= TestBasicPlanning();
  all_passed &= TestStop();

  if (all_passed)
  {
    spdlog::info("All JointPlanner tests PASSED!");
    return 0;
  }

  spdlog::error("Some JointPlanner tests FAILED!");
  return 1;
}
