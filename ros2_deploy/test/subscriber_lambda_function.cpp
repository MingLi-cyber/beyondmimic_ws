#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace {

constexpr char kTopicName[] = "topic";

class MinimalSubscriber : public rclcpp::Node {
 public:
  MinimalSubscriber() : Node("minimal_subscriber") {
    auto topic_callback = [this](std_msgs::msg::String::UniquePtr msg) {
      RCLCPP_INFO(get_logger(), "Received [%zu] on '%s': '%s'",
                  message_count_++, kTopicName, msg->data.c_str());
    };

    subscription_ = create_subscription<std_msgs::msg::String>(
        kTopicName, 10, topic_callback);

    RCLCPP_INFO(get_logger(), "Listening for test messages on topic '%s'",
                kTopicName);
  }

 private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  std::size_t message_count_ = 0;
};

}  // namespace

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MinimalSubscriber>());
  rclcpp::shutdown();
  return 0;
}
