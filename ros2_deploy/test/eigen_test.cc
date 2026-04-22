#include <chrono>
#include <iostream>
#include <sstream>

#include <Eigen/Dense>
#include <spdlog/spdlog.h>

Eigen::MatrixXd MatrixPower(const Eigen::MatrixXd& A, int power) {
  if (power == 0) {
    return Eigen::MatrixXd::Identity(A.rows(), A.cols());
  }

  Eigen::MatrixXd result = Eigen::MatrixXd::Identity(A.rows(), A.cols());
  Eigen::MatrixXd base = A;
  int current_power = power;

  while (current_power > 0) {
    if (current_power % 2 == 1) {
      result = result * base;
    }
    base = base * base;
    current_power /= 2;
  }

  return result;
}

int main() {
  Eigen::MatrixXd A(3, 3);
  A << 1, 2, 3, 4, 5, 6, 7, 8, 9;
  const auto B = A.transpose();
  const auto A_squared = MatrixPower(A, 2);

  std::ostringstream a_stream;
  a_stream << A;
  std::ostringstream b_stream;
  b_stream << B;
  std::ostringstream squared_stream;
  squared_stream << A_squared;

  spdlog::info("Original Matrix A:\n{}", a_stream.str());
  spdlog::info("Transpose Matrix B:\n{}", b_stream.str());
  spdlog::info("A^2:\n{}", squared_stream.str());

  return 0;
}
