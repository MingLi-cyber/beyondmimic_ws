#pragma once

#include <cstdint>
#include <vector>

#include <spdlog/spdlog.h>

namespace robo
{

  struct JoyRaw
  {
    std::vector<float> axes;
    std::vector<int32_t> buttons;
  };

  struct JoyCommand
  {

    int fsm_id;
    double linear_x = 0.0;  // 前后，左摇杆纵轴 axis 1，[-1, 1]
    double linear_y = 0.0;  // 左右，左摇杆横轴 axis 0，[-1, 1]
    double linear_z = 0.0;  // 上下，右摇杆纵轴 axis 3，[-1, 1]
    double angular_z = 0.0; // 转向，右摇杆横轴 axis 2，[-1, 1]
  };

  struct JoyMapping
  {
    const char *profile_name = "dinput";
    int btn_lb = 4;
    int btn_rb = 5;
    int btn_a = 1;
    int btn_b = 2;
    int btn_x = 0;
    int btn_y = 3;
    int btn_start = 9;
    int axis_left_x = 0;
    int axis_left_y = 1;
    int axis_right_x = 2;
    int axis_right_y = 3;
  };

  class JoyStick
  {
  public:
    JoyStick();
    ~JoyStick() = default;

    // axis 0 → linear_y（左摇杆横轴，左右）
    // axis 1 → linear_x（左摇杆纵轴，前后）
    // axis 3 → linear_z（右摇杆纵轴，上下）
    // axis 2 → angular_wz（右摇杆横轴，转向）
    void Update(const JoyRaw &raw);

    JoyCommand Cmd() const { return joy_cmd_; }

  private:
    JoyMapping ResolveMapping(const JoyRaw &raw);
    static bool IsPressed(const JoyRaw &raw, int idx);
    static float AxisValue(const JoyRaw &raw, int idx);

    JoyCommand joy_cmd_;
    JoyMapping active_mapping_;
    bool mapping_logged_ = false;
    static constexpr float AXIS_DEAD_ZONE = 0.06f;
    static float ApplyDeadZone(float raw_value, float dead_zone);
  };

} // namespace robo
