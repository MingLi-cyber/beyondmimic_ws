#ifndef FSM_ROBO_H
#define FSM_ROBO_H

#include "robot_model.h"
#include "fsm_id.h"

#include "mode/damping_mode.h"
#include "mode/rl_gait_mode.h"
#include "mode/stand_mode.h"

namespace robo
{

  class FSM
  {
  public:
    explicit FSM(RobotModel &robot_model);
    FSM() = default;
    ~FSM() = default;

    void Initialize(RobotModel &robot_model);
    void Run(RobotModel &robot_model);
    bool CheckSafety(RobotModel &robot_model);
    const RobotCommand &Command() const { return command_; }

  private:
    int fsm_id_;
    int last_fsm_id_ = -1;
    bool mode_switch_ = false;

    RobotCommand command_;

    DampingMode damping_mode_;
    StandMode stand_mode_;
    RlGaitMode rl_gait_mode_;
  };

} // namespace robo

#endif
