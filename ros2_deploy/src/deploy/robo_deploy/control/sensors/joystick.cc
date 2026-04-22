#include "joystick.h"

namespace robo
{
  JoyMapping JoyStick::ResolveMapping(const JoyRaw &raw)
  {
    JoyMapping mapping;
    // Heuristic:
    // - 10 buttons -> Logitech DInput style
    // - >=11 buttons -> Xbox/XInput style (START often at button 7)
    if (raw.buttons.size() >= 11)
    {
      mapping.profile_name = "xinput";
      mapping.btn_lb = 4;
      mapping.btn_rb = 5;
      mapping.btn_a = 0;
      mapping.btn_b = 1;
      mapping.btn_x = 2;
      mapping.btn_y = 3;
      mapping.btn_start = 7;
      mapping.axis_left_x = 0;
      mapping.axis_left_y = 1;
      mapping.axis_right_x = 3;
      mapping.axis_right_y = 4;
    }
    return mapping;
  }

  bool JoyStick::IsPressed(const JoyRaw &raw, int idx)
  {
    return idx >= 0 && idx < static_cast<int>(raw.buttons.size()) && raw.buttons[idx];
  }

  float JoyStick::AxisValue(const JoyRaw &raw, int idx)
  {
    if (idx >= 0 && idx < static_cast<int>(raw.axes.size()))
    {
      return raw.axes[idx];
    }
    return 0.0f;
  }

  JoyStick::JoyStick()
  {
    const bool sim_enabled = std::string(std::getenv("SIM_ENABLE")) == "true";
    if (sim_enabled)
    {
      joy_cmd_.fsm_id = 1; // default to StandMode in simulation
      spdlog::info("[JoyStick] Simulation mode enabled, default fsm_id set to {}", joy_cmd_.fsm_id);
    }
    else
    {
      joy_cmd_.fsm_id = 0; // default to DampingMode in real robot
      spdlog::info("[JoyStick] Real robot mode enabled, default fsm_id set to {}", joy_cmd_.fsm_id);
    }
  }

  float JoyStick::ApplyDeadZone(float raw_value, float dead_zone)
  {
    if (std::abs(raw_value) < dead_zone)
    {
      return 0.0f;
    }
    return (raw_value - dead_zone * std::copysign(1.0f, raw_value)) /
           (1.0f - dead_zone);
  }

  void JoyStick::Update(const JoyRaw &raw)
  {
    if (raw.axes.empty() || raw.buttons.empty())
    {
      return;
    }

    active_mapping_ = ResolveMapping(raw);
    if (!mapping_logged_)
    {
      spdlog::info(
          "[JoyStick] profile={}, buttons={}, axes={}, idx(lb={}, rb={}, a={}, b={}, x={}, y={}, start={}), axis(lx={}, ly={}, rx={}, ry={})",
          active_mapping_.profile_name,
          raw.buttons.size(),
          raw.axes.size(),
          active_mapping_.btn_lb,
          active_mapping_.btn_rb,
          active_mapping_.btn_a,
          active_mapping_.btn_b,
          active_mapping_.btn_x,
          active_mapping_.btn_y,
          active_mapping_.btn_start,
          active_mapping_.axis_left_x,
          active_mapping_.axis_left_y,
          active_mapping_.axis_right_x,
          active_mapping_.axis_right_y);
      mapping_logged_ = true;
    }

    const bool lb = IsPressed(raw, active_mapping_.btn_lb);
    const bool rb = IsPressed(raw, active_mapping_.btn_rb);
    const bool a = IsPressed(raw, active_mapping_.btn_a);
    const bool b = IsPressed(raw, active_mapping_.btn_b);
    const bool x = IsPressed(raw, active_mapping_.btn_x);
    const bool y = IsPressed(raw, active_mapping_.btn_y);
    const bool start = IsPressed(raw, active_mapping_.btn_start);

    if (!lb) // not pressed LB left axis is only controlling linear_x
    {
      joy_cmd_.linear_x = ApplyDeadZone(
          AxisValue(raw, active_mapping_.axis_left_y), AXIS_DEAD_ZONE);
    }
    else // pressed LB left axis is only controlling linear_y
    {
      joy_cmd_.linear_y = ApplyDeadZone(
          AxisValue(raw, active_mapping_.axis_left_x), AXIS_DEAD_ZONE);
    }

    if (!rb) // not pressed RB right axis is only controlling angular_z
    {
      joy_cmd_.angular_z = ApplyDeadZone(
          AxisValue(raw, active_mapping_.axis_right_x), AXIS_DEAD_ZONE);
    }
    else // pressed RB right axis is only controlling linear_z
    {
      joy_cmd_.linear_z = ApplyDeadZone(
          AxisValue(raw, active_mapping_.axis_right_y), AXIS_DEAD_ZONE);
    }

    if (lb && rb) // LB + RB DampingMode
    {
      joy_cmd_.fsm_id = 0;
    }

    if ((lb && a) || (start && a)) // LB + A (or START + A) StandMode
    {
      joy_cmd_.fsm_id = 1;
    }

    // Keep A+B legacy combo, and also accept RB+X / RB+Y.
    if ((a && b) || (rb && x) || (rb && y)) // RlGaitMode
    {
      joy_cmd_.fsm_id = 4;
    }
  }

} // namespace robo
