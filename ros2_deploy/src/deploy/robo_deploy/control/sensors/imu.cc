#include "imu.h"

namespace robo
{

  IMU::IMU(const Eigen::Vector3d &euler_install, double acc_g)
  {
    is_initialized_ = false;
    R_imu02init_.setIdentity();
    euler_install_ = euler_install;
    acc_g_ = acc_g;

    imu_filter_ = new KalmanFilter(9, 9);
    Eigen::MatrixXd R_imu = Eigen::MatrixXd::Identity(9, 9);
    Eigen::VectorXd R_diag_elements(9);
    R_diag_elements << 10 * Eigen::Vector3d::Ones(),
        100 * Eigen::Vector3d::Ones(), 100 * Eigen::Vector3d::Ones();
    R_imu.diagonal() = R_diag_elements;
    imu_filter_->SetInitialState(Eigen::VectorXd::Zero(9),
                                 Eigen::MatrixXd::Identity(9, 9));
    imu_filter_->SetSystemModel(Eigen::MatrixXd::Identity(9, 9),
                                Eigen::VectorXd::Zero(9),
                                Eigen::MatrixXd::Identity(9, 9));
    imu_filter_->SetMeasurementModel(Eigen::MatrixXd::Identity(9, 9),
                                     Eigen::VectorXd::Zero(9), R_imu);
  }

  IMU::~IMU() { delete imu_filter_; }

  void IMU::Update(Orientation &ori_base_local, Orientation &ori_base_world)
  {

    // 1. 输入数据
    Eigen::Vector3d euler_imu02imu = ori_base_world.euler; // IMU 相对 Imu0 的欧拉角
    Eigen::Vector3d omega_imu = ori_base_local.omega;      // IMU 坐标系角速度
    Eigen::Vector3d acc_imu = ori_base_local.acc;          // IMU 坐标系加速度

    // 2. 基础旋转矩阵 (Standard R_body_to_world convention)
    const Eigen::Matrix3d R_base2imu = EulerToRotationMatrix(euler_install_);
    const Eigen::Matrix3d R_imu2base = R_base2imu.transpose();
    const Eigen::Matrix3d R_imu02imu = EulerToRotationMatrix(euler_imu02imu);

    // 3. Base 相对于 Imu0 的姿态: R_base2imu0 = R_imu2imu0 * R_base2imu
    const Eigen::Matrix3d R_imu02base = R_imu02imu * R_imu2base;

    // 4. 初始化 yaw 基准（将算法启动瞬间的 Yaw 定义为 World 的 0 度）
    if (!is_initialized_)
    {
      Eigen::Vector3d euler_init = RotationMatrixToEuler(R_imu02base);
      R_imu02init_ = EulerToRotationMatrix(euler_init[0], 0, 0); // 只记录初始 yaw
      is_initialized_ = true;
    }

    // 5. World 到 Base 的完整姿态 (R_base2world)
    // R_base2world = R_init_yaw.transpose() * R_base2imu0
    const Eigen::Matrix3d R_base2world = R_imu02init_.transpose() * R_imu02base;
    const Eigen::Quaterniond quat_world2base = RotationMatrixToQuaternion(R_base2world);
    const Eigen::Vector3d euler_world2base = RotationMatrixToEuler(R_base2world);

    // 6. Local 到 Base 的姿态 (Heading Frame: 只保留 roll/pitch)
    Eigen::Vector3d euler_local2base(0, euler_world2base[1], euler_world2base[2]);
    const Eigen::Quaterniond quat_local2base = EulerToQuaternion(euler_local2base);

    // 7. Base 系原始向量数据
    const Eigen::Vector3d omega_base = R_imu2base * omega_imu;
    const Eigen::Vector3d acc_base = R_imu2base * acc_imu;

    // 8. 重力补偿
    // acc_g_ = -9.81, g_world 为负方向
    const Eigen::Vector3d g_world(0, 0, acc_g_);
    // 将世界系重力向量转换到本体系: v_base = R_base2world.transpose() * v_world
    const Eigen::Vector3d g_base = R_base2world.transpose() * g_world;
    // 线加速度补偿: a_linear = a_measured + g (向量相加实现抵消)
    const Eigen::Vector3d acc_lin_base = acc_base + g_base;

    // 9. World 系向量数据 (Base -> World)
    const Eigen::Vector3d omega_world = R_base2world * omega_base;
    const Eigen::Vector3d acc_world = R_base2world * acc_lin_base;

    // 10. Local 系向量数据 (World -> Local)
    // Local 系与 World 系只差当前 Yaw
    const Eigen::Matrix3d R_local2world = EulerToRotationMatrix(euler_world2base[0], 0, 0);
    const Eigen::Vector3d omega_local = R_local2world.transpose() * omega_world;
    const Eigen::Vector3d acc_local = R_local2world.transpose() * acc_world;

    // 11. 欧拉角导数 (低频波动下简化处理)
    const Eigen::Vector3d euler_dot_local = omega_local;
    const Eigen::Vector3d euler_dot_world = omega_world;

    // 12. 最终输出赋值
    ori_base_local.euler = euler_local2base;
    ori_base_local.quat = quat_local2base; // 只含 roll/pitch 的 Heading Frame 姿态
    ori_base_local.acc = acc_local;
    ori_base_local.omega = omega_local;
    ori_base_local.euler_dot = euler_dot_local;

    ori_base_world.euler = euler_world2base;
    ori_base_world.quat = quat_world2base; // 包含 Yaw 的完整姿态
    ori_base_world.acc = acc_world;
    ori_base_world.omega = omega_world;
    ori_base_world.euler_dot = euler_dot_world;
  }

} // namespace robo
