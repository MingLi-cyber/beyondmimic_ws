#ifndef IMU_H
#define IMU_H

#include <Eigen/Dense>

#include "../../math/math_utils.h"
#include "../../math/kalman_filter.h"

#include "spdlog/spdlog.h"

namespace robo
{

  struct Orientation
  {
    Eigen::Vector3d euler;
    Eigen::Quaterniond quat;
    Eigen::Vector3d acc;
    Eigen::Vector3d omega;
    Eigen::Vector3d euler_dot;
  };

  class IMU
  {
  public:
    IMU(const Eigen::Vector3d &euler_install = Eigen::Vector3d::Zero(),
        double acc_g = -9.81);
    ~IMU();

    void Update(Orientation &ori_base_local, Orientation &ori_base_world);

  private:
    KalmanFilter *imu_filter_;
    Eigen::Vector3d euler_install_;
    double acc_g_;
    bool is_initialized_;
    Eigen::Matrix3d R_imu02init_;
  };

} // namespace robo

#endif
