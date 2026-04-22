#include "fsm.h"

namespace robo
{

  FSM::FSM(RobotModel &robot_model)
  {
    Initialize(robot_model);
  }

  void FSM::Initialize(RobotModel &robot_model)
  {
    command_.joint_names = robot_model.joint_names();
    command_.Resize(command_.joint_names.size());
    fsm_id_ = static_cast<int>(FsmId::DampingMode);
  }

  void FSM::Run(RobotModel &robot_model)
  {
    if (command_.joint_names.empty())
    {
      Initialize(robot_model);
    }

    fsm_id_ = robot_model.fsm_id();
    mode_switch_ = (fsm_id_ != last_fsm_id_);
    if (mode_switch_)
    {
      spdlog::info("[FSM] FsmId: {}", fsm_id_);
      last_fsm_id_ = fsm_id_;
    }

    switch (fsm_id_)
    {
    case static_cast<int>(FsmId::DampingMode):
      if (mode_switch_)
      {
        damping_mode_.Initialize(robot_model);
      }
      damping_mode_.Run(robot_model);
      command_ = damping_mode_.Command();
      break;

    case static_cast<int>(FsmId::StandMode):
      if (mode_switch_)
      {
        stand_mode_.Initialize(robot_model);
      }
      stand_mode_.Run(robot_model);
      command_ = stand_mode_.Command();
      break;

    case static_cast<int>(FsmId::RLGaitMode):
      if (mode_switch_)
      {
        rl_gait_mode_.Initialize(robot_model);
      }
      rl_gait_mode_.Run(robot_model);
      command_ = rl_gait_mode_.Command();
      break;

    default:
      break;
    }

    if (!CheckSafety(robot_model))
    {
      spdlog::error("[FSM] Robot is in unsafe state!!!");
      return;
    }
  }

  bool FSM::CheckSafety(RobotModel &robot_model)
  {
    for (const auto &limit : robot_model.joint_limits())
    {
      int index = static_cast<int>(limit.joint);
      if (robot_model.q[index + 6] < limit.q_min ||
          robot_model.q[index + 6] > limit.q_max)
      {
        spdlog::error("[FSM] q of Joint {} is out of range! q is {}", robot_model.joint_names()[index], robot_model.q[index + 6]);
        return false;
      }
      if (robot_model.qdot[index + 6] < -limit.qdot ||
          robot_model.qdot[index + 6] > limit.qdot)
      {
        spdlog::error("[FSM] qdot of Joint {} is out of range! qdot is {}", robot_model.joint_names()[index], robot_model.qdot[index + 6]);
        return false;
      }
      if (command_.torque[index] < -limit.tau || command_.torque[index] > limit.tau)
      {
        spdlog::error("[FSM] tau of Joint {} is out of range! tau is {}", robot_model.joint_names()[index], command_.torque[index]);
      }
      if (command_.torque_feedforward[index] < -limit.tau || command_.torque_feedforward[index] > limit.tau)
      {
        spdlog::error("[FSM] tau_ff of Joint {} is out of range! tau is {}", robot_model.joint_names()[index], command_.torque_feedforward[index]);
      }
    }
    return true;
  }

} // namespace robo
