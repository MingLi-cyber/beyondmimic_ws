#ifndef FSM_ID_H
#define FSM_ID_H

namespace robo
{
  enum class FsmId
  {
    DampingMode = 0,
    StandMode = 1,
    FootGaitMode = 2,
    JumpMode = 3,
    RLGaitMode = 4,

    MpcTest = 100,
    LqrTest = 101,
    RlTest = 102,
  };
} // namespace robo
#endif