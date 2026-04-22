#include <Eigen/Dense>

#include "../math/robo_math.h"
#include <spdlog/spdlog.h>

int main() {
  const Eigen::Vector3d start_pos(10.0, 0.0, 1.0);
  const Eigen::Vector3d end_pos(20.0, 0.0, 3.0);
  for (double t = 0.0; t < 0.4; t += 0.05) {
    const Eigen::Vector3d result =
        robo::CubicPolynomial(start_pos, end_pos, t, 0.4);
    spdlog::info("t={:.2f}, result.z()={:.6f}", t, result.z());
  }
  return 0;
}
