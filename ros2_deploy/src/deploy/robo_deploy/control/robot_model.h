#ifndef ROBOT_MODEL_H
#define ROBOT_MODEL_H

#include <Eigen/Dense>

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "sensors/imu.h"
#include "sensors/joystick.h"

#include <spdlog/spdlog.h>

#include "pinocchio/algorithm/center-of-mass.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/parsers/urdf.hpp"

namespace robo
{

  enum class RuntimeMode
  {
    SIM,
    REAL
  };

  enum class PinoJoints
  {
    universe = 0,
    root_joint,
    HEAD_YAW_J1,
    HEAD_PITCH_J2,
    SHOULDER_PITCH_L_J1,
    SHOULDER_ROLL_L_J2,
    ELBOW_PITCH_L_J3,
    ELBOW_YAW_L_J4,
    WRIST_PITCH_L_J5,
    WRIST_YAW_L_J6,
    WRIST_ROLL_L_J7,
    SHOULDER_PITCH_R_J1,
    SHOULDER_ROLL_R_J2,
    ELBOW_PITCH_R_J3,
    ELBOW_YAW_R_J4,
    WRIST_PITCH_R_J5,
    WRIST_YAW_R_J6,
    WRIST_ROLL_R_J7,
    WAIST_YAW,
    WAIST_ROLL,
    HIP_PITCH_L_J1,
    HIP_ROLL_L_J2,
    HIP_YAW_L_J3,
    KNEE_PITCH_L_J4,
    ANKLE_PITCH_L_J5,
    ANKLE_ROLL_L_J6,
    HIP_PITCH_R_J1,
    HIP_ROLL_R_J2,
    HIP_YAW_R_J3,
    KNEE_PITCH_R_J4,
    ANKLE_PITCH_R_J5,
    ANKLE_ROLL_R_J6,
  };

  enum class Joints
  {
    HEAD_YAW_J1 = 0,
    HEAD_PITCH_J2,
    SHOULDER_PITCH_L_J1,
    SHOULDER_ROLL_L_J2,
    ELBOW_PITCH_L_J3,
    ELBOW_YAW_L_J4,
    WRIST_PITCH_L_J5,
    WRIST_YAW_L_J6,
    WRIST_ROLL_L_J7,
    SHOULDER_PITCH_R_J1,
    SHOULDER_ROLL_R_J2,
    ELBOW_PITCH_R_J3,
    ELBOW_YAW_R_J4,
    WRIST_PITCH_R_J5,
    WRIST_YAW_R_J6,
    WRIST_ROLL_R_J7,
    WAIST_YAW,
    WAIST_ROLL,
    HIP_PITCH_L_J1,
    HIP_ROLL_L_J2,
    HIP_YAW_L_J3,
    KNEE_PITCH_L_J4,
    ANKLE_PITCH_L_J5,
    ANKLE_ROLL_L_J6,
    HIP_PITCH_R_J1,
    HIP_ROLL_R_J2,
    HIP_YAW_R_J3,
    KNEE_PITCH_R_J4,
    ANKLE_PITCH_R_J5,
    ANKLE_ROLL_R_J6,
  };

  constexpr int kNumJoints = static_cast<int>(Joints::ANKLE_ROLL_R_J6) + 1;

  struct JointState
  {
    std::vector<std::string> names;
    std::vector<double> positions;
    std::vector<double> velocities;
    std::vector<double> efforts;
  };

  struct ImuState
  {
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d linear_acceleration = Eigen::Vector3d::Zero();
  };

  struct RobotState
  {
    JointState joints;
    ImuState imu;
    JoyRaw joy_raw;
    double loop_dt = 0.001;
  };

  struct RobotCommand
  {
    std::vector<std::string> joint_names;
    Eigen::VectorXd position;
    Eigen::VectorXd velocity;
    Eigen::VectorXd torque;
    Eigen::VectorXd torque_feedforward;
    Eigen::VectorXd stiffness;
    Eigen::VectorXd damping;

    void Resize(std::size_t size)
    {
      position = Eigen::VectorXd::Zero(size);
      velocity = Eigen::VectorXd::Zero(size);
      torque = Eigen::VectorXd::Zero(size);
      torque_feedforward = Eigen::VectorXd::Zero(size);
      stiffness = Eigen::VectorXd::Zero(size);
      damping = Eigen::VectorXd::Zero(size);
    }
    void SetZero()
    {
      velocity.setZero();
      torque.setZero();
      torque_feedforward.setZero();
      stiffness.setZero();
      damping.setZero();
    }
  };

  struct Limits
  {
    Joints joint;
    double q_min;
    double q_max;
    double qdot;
    double tau;
  };

  class RobotModel
  {
  public:
    RobotModel();
    ~RobotModel() = default;

    void Initialize();
    void UpdateJointStates(const RobotState &robot);
    void UpdateModel();

    void SetRuntimeMode(RuntimeMode mode) { runtime_mode_ = mode; }
    RuntimeMode runtime_mode() const { return runtime_mode_; }

    pinocchio::Model &pino_model() { return pino_model_; }
    pinocchio::Data &pino_data() { return pino_data_; }
    pinocchio::Model &pino_model_fixed() { return pino_model_fixed_; }
    pinocchio::Data &pino_data_fixed() { return pino_data_fixed_; }

    const std::vector<Limits> &joint_limits() const { return joint_limits_; }

    JoyCommand joy_cmd() const { return joystick_->Cmd(); }
    int fsm_id() const { return joystick_->Cmd().fsm_id; }

    const std::vector<std::string> &joint_names() const { return joint_names_; }
    int pin_to_ros(int pin_idx) const { return idx_pin_to_ros_[pin_idx]; }

    Eigen::MatrixXd GetJointJ(PinoJoints pino_joint);
    Eigen::MatrixXd GetJointJdot(PinoJoints pino_joint);
    Eigen::Vector3d GetJointPlacement(PinoJoints pino_joint);
    Eigen::Vector3d GetJointVelocity(PinoJoints pino_joint);

    pinocchio::FrameIndex GetFrameId(const std::string &frame_name);
    Eigen::MatrixXd GetFrameJ(pinocchio::FrameIndex frame_id);
    Eigen::MatrixXd GetFrameJdot(pinocchio::FrameIndex frame_id);
    Eigen::MatrixXd GetFrameJ(const std::string &frame_name);
    Eigen::MatrixXd GetFrameJdot(const std::string &frame_name);
    Eigen::Vector3d GetFramePlacement(pinocchio::FrameIndex frame_id);
    Eigen::Vector3d GetFramePlacement(const std::string &frame_name);
    Eigen::Vector3d GetFrameVelocity(pinocchio::FrameIndex frame_id);
    Eigen::Vector3d GetFrameVelocity(const std::string &frame_name);

    double loop_dt;
    Eigen::VectorXd q_pin;
    Eigen::VectorXd q;
    Eigen::VectorXd qdot;
    Eigen::VectorXd qddot;
    Eigen::VectorXd tau_fb;
    Eigen::VectorXd initpos;
    Eigen::VectorXd q_pin_fixed;
    Eigen::VectorXd qdot_fixed;
    Eigen::Matrix3d R_HW;
    Eigen::Matrix3d R_WH;
    Eigen::Matrix3d R_WB;
    Eigen::Matrix3d R_BW;
    Eigen::Matrix3d R_HB;
    Eigen::Vector3d omega_b;

    Eigen::MatrixXd M;
    Eigen::MatrixXd M_inverse;
    Eigen::VectorXd C;
    Eigen::VectorXd G;
    Eigen::MatrixXd S;
    Eigen::MatrixXd S_transpose_pinv;
    double mass;

    Orientation ori_base_local_;
    Orientation ori_base_world_;

  private:
    void LoadPinocchioModels();
    void LoadInitPos();
    void BuildJointMapping(const std::vector<std::string> &joint_names);
    void UpdateKinematic();
    void UpdateDynamic();
    void UpdateMisc();

    pinocchio::Model pino_model_;
    pinocchio::Data pino_data_;
    pinocchio::Model pino_model_fixed_;
    pinocchio::Data pino_data_fixed_;

    std::vector<Limits> joint_limits_;

    std::array<int, kNumJoints> idx_pin_to_ros_;
    std::array<int, kNumJoints> idx_ros_to_pin_;
    std::vector<std::string> joint_names_;
    std::unordered_map<std::string, pinocchio::FrameIndex> frame_id_cache_;

    std::shared_ptr<IMU> imu_;
    std::shared_ptr<JoyStick> joystick_;
    bool joint_mapping_initialized_ = false;

    RuntimeMode runtime_mode_ = RuntimeMode::SIM;
    int fsm_id_ = 0;
  };

} // namespace robo

#endif
