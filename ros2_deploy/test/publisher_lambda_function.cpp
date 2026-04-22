#include <chrono>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include <sys/wait.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace {

using namespace std::chrono_literals;

constexpr char kTopicName[] = "topic";
constexpr auto kPublishPeriod = 500ms;
constexpr auto kBagRecordDuration = std::chrono::seconds(3);

pid_t g_bag_recorder_pid = -1;

std::filesystem::path GetWorkspaceRoot() {
  const char* project_root = std::getenv("PROJECT_ROOT_DIR");
  if (project_root != nullptr && project_root[0] != '\0') {
    return std::filesystem::path(project_root);
  }
  return std::filesystem::path(ROBO_DEPLOY_WORKSPACE_ROOT);
}

std::string GetCurrentDateTimeTag() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t now_time = std::chrono::system_clock::to_time_t(now);

  std::tm local_time{};
  localtime_r(&now_time, &local_time);

  std::ostringstream stream;
  stream << std::put_time(&local_time, "%Y%m%d_%H%M%S");
  return stream.str();
}

bool IsBagRecorderRunning() { return g_bag_recorder_pid > 0; }

void StopBagRecorder() {
  if (!IsBagRecorderRunning()) {
    return;
  }

  if (kill(g_bag_recorder_pid, SIGTERM) != 0) {
    std::perror("Failed to stop ros2 bag recorder");
    g_bag_recorder_pid = -1;
    return;
  }

  int status = 0;
  waitpid(g_bag_recorder_pid, &status, 0);
  g_bag_recorder_pid = -1;
}

std::filesystem::path MakeBagOutputPath() {
  const std::filesystem::path data_dir = GetWorkspaceRoot() / "data";
  std::filesystem::create_directories(data_dir);
  return data_dir / ("ros2_bag_" + GetCurrentDateTimeTag());
}

bool StartBagRecorder(const std::filesystem::path& bag_output_path,
                      const rclcpp::Logger& logger) {
  g_bag_recorder_pid = fork();
  if (g_bag_recorder_pid == 0) {
    execlp("ros2", "ros2", "bag", "record", "-a", "-o",
           bag_output_path.c_str(), nullptr);
    std::perror("Failed to start ros2 bag recorder");
    std::exit(EXIT_FAILURE);
  }

  if (g_bag_recorder_pid < 0) {
    RCLCPP_ERROR(logger, "Failed to fork ros2 bag recorder process");
    g_bag_recorder_pid = -1;
    return false;
  }

  RCLCPP_INFO(logger, "Started ros2 bag recorder pid=%d output=%s",
              g_bag_recorder_pid, bag_output_path.string().c_str());
  return true;
}

class MinimalPublisher : public rclcpp::Node {
 public:
  MinimalPublisher() : Node("minimal_publisher"), start_time_(Clock::now()) {
    publisher_ = create_publisher<std_msgs::msg::String>(kTopicName, 10);

    auto publish_callback = [this]() { PublishMessage(); };
    timer_ = create_wall_timer(kPublishPeriod, publish_callback);

    RCLCPP_INFO(get_logger(), "Publishing test messages on topic '%s'",
                kTopicName);
  }

 private:
  using Clock = std::chrono::steady_clock;

  void PublishMessage() {
    const auto elapsed = Clock::now() - start_time_;
    if (!bag_record_stop_requested_ && elapsed >= kBagRecordDuration &&
        IsBagRecorderRunning()) {
      bag_record_stop_requested_ = true;
      RCLCPP_INFO(get_logger(), "Recording window reached %.1f seconds",
                  std::chrono::duration<double>(kBagRecordDuration).count());
      StopBagRecorder();
      RCLCPP_INFO(get_logger(), "Stopped ros2 bag recorder");
    }

    std_msgs::msg::String message;
    message.data = "Hello, world! " + std::to_string(message_count_++);

    RCLCPP_INFO(
        get_logger(), "Publishing [%zu] after %.3f s: '%s'", message_count_ - 1,
        std::chrono::duration<double>(elapsed).count(), message.data.c_str());
    publisher_->publish(message);
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  Clock::time_point start_time_;
  std::size_t message_count_ = 0;
  bool bag_record_stop_requested_ = false;
};

}  // namespace

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<MinimalPublisher>();
  rclcpp::on_shutdown([logger = node->get_logger()]() mutable {
    if (IsBagRecorderRunning()) {
      StopBagRecorder();
      RCLCPP_INFO(logger, "Stopped ros2 bag recorder during shutdown");
    }
  });

  const std::filesystem::path bag_output_path = MakeBagOutputPath();
  if (!StartBagRecorder(bag_output_path, node->get_logger())) {
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
