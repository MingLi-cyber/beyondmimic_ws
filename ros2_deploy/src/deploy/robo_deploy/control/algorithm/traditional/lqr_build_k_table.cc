#include "fstream"
#include "src/deploy/robo_deploy/control/algorithm/traditional/lqr.h"

#include "rclcpp/rclcpp.hpp"

#include <spdlog/fmt/ostr.h>
#include <spdlog/spdlog.h>

namespace robo
{

} // namespace robo

void SaveTableToFile(const std::string &filename,
                     const std::vector<double> &h_list,
                     const std::vector<Eigen::MatrixXd> &K_table)
{
  std::ofstream ofs(filename, std::ios::binary);
  if (!ofs)
  {
    std::cerr << "Failed to open file for writing: " << filename << "\n";
    return;
  }

  size_t n = h_list.size();
  size_t rows = K_table[0].rows();
  size_t cols = K_table[0].cols();

  ofs.write(reinterpret_cast<const char *>(&n), sizeof(size_t));
  ofs.write(reinterpret_cast<const char *>(&rows), sizeof(size_t));
  ofs.write(reinterpret_cast<const char *>(&cols), sizeof(size_t));

  for (size_t i = 0; i < n; ++i)
  {
    ofs.write(reinterpret_cast<const char *>(&h_list[i]), sizeof(double));
    ofs.write(reinterpret_cast<const char *>(K_table[i].data()),
              sizeof(double) * rows * cols);
  }

  ofs.close();
}

void LoadTableFromFile(const std::string &filename, std::vector<double> &h_list,
                       std::vector<Eigen::MatrixXd> &K_table)
{
  std::ifstream ifs(filename, std::ios::binary);
  if (!ifs)
  {
    std::cerr << "Failed to open file for reading: " << filename << "\n";
    return;
  }

  size_t n = 0, rows = 0, cols = 0;
  ifs.read(reinterpret_cast<char *>(&n), sizeof(size_t));
  ifs.read(reinterpret_cast<char *>(&rows), sizeof(size_t));
  ifs.read(reinterpret_cast<char *>(&cols), sizeof(size_t));

  h_list.resize(n);
  K_table.resize(n, Eigen::MatrixXd(rows, cols));

  for (size_t i = 0; i < n; ++i)
  {
    ifs.read(reinterpret_cast<char *>(&h_list[i]), sizeof(double));
    ifs.read(reinterpret_cast<char *>(K_table[i].data()),
             sizeof(double) * rows * cols);
  }

  ifs.close();
}

int main(int argc, char **argv)
{
  // init ROS2
  rclcpp::init(argc, argv);
  auto message_handle = ROS::Publisher::getInstance();
  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  executor->add_node(message_handle); // 将节点添加到执行器
  auto spin_func = [](std::shared_ptr<rclcpp::executors::MultiThreadedExecutor>
                          executor_ptr)
  {
    executor_ptr->spin(); // 启动多线程处理回调
    spdlog::info("ROS2 MultiThreadedExecutor exited");
  };
  auto spin_thread = std::thread(spin_func, executor);

  // Build LQR K table
  robo::RobotModel robot_model;
  robo::Lqr lqr_controller;

  robot_model.Initialize();
  robot_model.UpdateModel();
  lqr_controller.is_build_table_ = true;
  lqr_controller.is_real_time_ = false;
  lqr_controller.set_link_length(0.22);
  std::vector<Eigen::MatrixXd> K_table;
  std::vector<double> h_list;

  while (lqr_controller.link_length() <= 0.72)
  {
    lqr_controller.Run(robot_model);
    h_list.push_back(lqr_controller.link_length());
    K_table.push_back(lqr_controller.K());
    lqr_controller.set_link_length(lqr_controller.link_length() + 0.01);
    spdlog::info("lqr_controller.link_length(): {}",
                 lqr_controller.link_length());
  }

  std::string filename =
      "src/deploy/robo_deploy/control/algorithm/traditional/lqr_table.bin";
  SaveTableToFile(filename, h_list, K_table);
  std::vector<Eigen::MatrixXd> K_table_read;
  std::vector<double> h_list_read;
  LoadTableFromFile(filename, h_list_read, K_table_read);

  for (auto c : K_table)
  {
    spdlog::info("K_table: {}", fmt::streamed(c));
  }
  for (auto c : K_table_read)
  {
    spdlog::info("K_table: {}", fmt::streamed(c));
  }

  spdlog::info("FLAG");
  executor->cancel();
  spdlog::info("FLAG");
  rclcpp::shutdown();
  spdlog::info("FLAG");
  spin_thread.join();
  spdlog::info("FLAG");
  message_handle = nullptr;

  return 0;
}
