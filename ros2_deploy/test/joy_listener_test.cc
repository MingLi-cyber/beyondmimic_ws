#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

class JoyListenerTest : public rclcpp::Node {
 public:
  JoyListenerTest()
      : Node("joy_listener_test"),
        axis_threshold_(declare_parameter<double>("axis_threshold", 1e-3)),
        joy_topic_(declare_parameter<std::string>("joy_topic", "/joy")) {
    subscription_ = create_subscription<sensor_msgs::msg::Joy>(
        joy_topic_, 10,
        std::bind(&JoyListenerTest::OnJoy, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
                "Listening to Joy messages on topic '%s' with axis threshold %.6f",
                joy_topic_.c_str(), axis_threshold_);
  }

 private:
  void OnJoy(const sensor_msgs::msg::Joy::SharedPtr msg) {
    if (!last_msg_) {
      last_msg_ = *msg;
      RCLCPP_INFO(
          get_logger(),
          "Received first Joy message: %zu buttons, %zu axes. Waiting for changes...",
          msg->buttons.size(), msg->axes.size());
      LogSnapshot(*msg);
      return;
    }

    if (last_msg_->buttons.size() != msg->buttons.size() ||
        last_msg_->axes.size() != msg->axes.size()) {
      RCLCPP_WARN(
          get_logger(),
          "Joy layout changed. Buttons: %zu -> %zu, axes: %zu -> %zu. Resetting baseline.",
          last_msg_->buttons.size(), msg->buttons.size(), last_msg_->axes.size(),
          msg->axes.size());
      last_msg_ = *msg;
      LogSnapshot(*msg);
      return;
    }

    bool has_change = false;

    for (std::size_t i = 0; i < msg->buttons.size(); ++i) {
      const int previous = last_msg_->buttons[i];
      const int current = msg->buttons[i];
      if (previous == current) {
        continue;
      }

      has_change = true;
      const char* state = current != 0 ? "pressed" : "released";
      RCLCPP_INFO(get_logger(), "button[%zu] %s (%d -> %d)", i, state, previous,
                  current);
    }

    for (std::size_t i = 0; i < msg->axes.size(); ++i) {
      const float previous = last_msg_->axes[i];
      const float current = msg->axes[i];
      if (std::fabs(current - previous) < axis_threshold_) {
        continue;
      }

      has_change = true;
      RCLCPP_INFO(get_logger(), "axis[%zu] %.4f -> %.4f", i, previous, current);
    }

    if (!has_change) {
      return;
    }

    last_msg_ = *msg;
  }

  void LogSnapshot(const sensor_msgs::msg::Joy& msg) const {
    RCLCPP_INFO(get_logger(), "buttons: %s",
                JoinIntegers(msg.buttons).c_str());
    RCLCPP_INFO(get_logger(), "axes   : %s", JoinFloats(msg.axes).c_str());
  }

  static std::string JoinIntegers(const std::vector<int32_t>& values) {
    std::ostringstream stream;
    stream << "[";
    for (std::size_t i = 0; i < values.size(); ++i) {
      if (i != 0) {
        stream << ", ";
      }
      stream << values[i];
    }
    stream << "]";
    return stream.str();
  }

  static std::string JoinFloats(const std::vector<float>& values) {
    std::ostringstream stream;
    stream << "[";
    for (std::size_t i = 0; i < values.size(); ++i) {
      if (i != 0) {
        stream << ", ";
      }
      stream.setf(std::ios::fixed);
      stream.precision(4);
      stream << values[i];
    }
    stream << "]";
    return stream.str();
  }

  double axis_threshold_;
  std::string joy_topic_;
  std::optional<sensor_msgs::msg::Joy> last_msg_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr subscription_;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JoyListenerTest>());
  rclcpp::shutdown();
  return 0;
}
