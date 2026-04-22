#include "robot_model.h"

#include "keyword_resolver.h"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include "math_utils.h"

namespace robo
{

  RobotModel::RobotModel()
  {
    LoadPinocchioModels();
    LoadInitPos();

    imu_ = std::make_shared<IMU>(Eigen::Vector3d(0.0, 0.0, 0.0));
    joystick_ = std::make_shared<JoyStick>();
    Initialize();
  }

  void RobotModel::LoadPinocchioModels()
  {
    std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
    std::string path = workspacePath + "/src/simulation/assets/resource/robot/dex_l1/urdf/dex_l1.urdf";
    const char *urdf_filename = path.c_str();

    pinocchio::JointModelFreeFlyer root_joint;
    pinocchio::urdf::buildModel(urdf_filename, root_joint, pino_model_);
    pino_data_ = pinocchio::Data(pino_model_);

    pinocchio::urdf::buildModel(urdf_filename, pino_model_fixed_);
    pino_data_fixed_ = pinocchio::Data(pino_model_fixed_);

    const int num_joints = static_cast<int>(pino_model_.names.size()) - 2;

    joint_limits_.clear();
    joint_limits_.reserve(kNumJoints);
    for (int pin_idx = 0; pin_idx < kNumJoints; ++pin_idx)
    {
      Limits lim;
      lim.joint = static_cast<Joints>(pin_idx);
      lim.q_min = pino_model_.lowerPositionLimit[7 + pin_idx];
      lim.q_max = pino_model_.upperPositionLimit[7 + pin_idx];
      lim.qdot = pino_model_.velocityLimit[6 + pin_idx];
      lim.tau = pino_model_.effortLimit[6 + pin_idx];
      joint_limits_.push_back(lim);
    }
    spdlog::info("[RobotModel] Joint limits loaded from URDF ({} joints):", joint_limits_.size());
    for (int pin_idx = 0; pin_idx < kNumJoints; ++pin_idx)
    {
      const auto &lim = joint_limits_[pin_idx];
      spdlog::info("[Limits] [{:2d}] {:30s}  q=[{:.3f}, {:.3f}]  qdot={:.3f}  tau={:.3f}",
                   pin_idx, pino_model_.names[2 + pin_idx],
                   lim.q_min, lim.q_max, lim.qdot, lim.tau);
    }
  }

  void RobotModel::Initialize()
  {
    if (runtime_mode_ == RuntimeMode::SIM)
    {
      spdlog::info("[RobotModel] Simulation mode enabled");
    }
    else
    {
      spdlog::info("[RobotModel] Real robot mode enabled");
    }

    loop_dt = 0.001;

    q = Eigen::VectorXd::Zero(kNumJoints + 6);
    q_pin = pinocchio::neutral(pino_model_);
    qdot = Eigen::VectorXd::Zero(kNumJoints + 6);
    qddot = Eigen::VectorXd::Zero(kNumJoints + 6);
    tau_fb = Eigen::VectorXd::Zero(kNumJoints);
    q_pin_fixed = pinocchio::neutral(pino_model_fixed_);
    qdot_fixed = Eigen::VectorXd::Zero(pino_model_fixed_.nv);

    M = Eigen::MatrixXd::Zero(kNumJoints + 6, kNumJoints + 6);
    M_inverse = Eigen::MatrixXd::Zero(kNumJoints + 6, kNumJoints + 6);
    C = Eigen::VectorXd::Zero(kNumJoints + 6);
    G = Eigen::VectorXd::Zero(kNumJoints + 6);
    S = Eigen::MatrixXd::Zero(kNumJoints, kNumJoints + 6);
    S.block(0, 6, kNumJoints, kNumJoints) =
        Eigen::MatrixXd::Identity(kNumJoints, kNumJoints);
    S_transpose_pinv = S;

    R_HW.setIdentity();
    R_WH.setIdentity();
    R_WB.setIdentity();
    R_BW.setIdentity();
    R_HB.setIdentity();
    omega_b.setZero();
    frame_id_cache_.clear();
  }

  void RobotModel::LoadInitPos()
  {
    std::string workspacePath = std::getenv("PROJECT_ROOT_DIR");
    YAML::Node config =
        YAML::LoadFile(workspacePath + "/src/deploy/config/l1/param/inference.yaml");
    const auto &default_q_node = config["default_joint_pos"];

    initpos = Eigen::VectorXd::Zero(kNumJoints);
    for (int pin_idx = 0; pin_idx < kNumJoints; ++pin_idx)
    {
      const std::string &joint_name = pino_model_.names[2 + pin_idx];
      const std::string key =
          ResolveKeyword(joint_name, default_q_node, "default_joint_pos");
      initpos[pin_idx] = default_q_node[key].as<double>();
    }

    spdlog::info("[RobotModel] initpos loaded from inference.yaml");
  }

  void RobotModel::BuildJointMapping(
      const std::vector<std::string> &joint_names)
  {
    idx_pin_to_ros_.fill(-1);
    idx_ros_to_pin_.fill(-1);
    if (static_cast<int>(joint_names.size()) != kNumJoints)
    {
      throw std::runtime_error("JointState joint count mismatch: expected " +
                               std::to_string(kNumJoints) + ", got " +
                               std::to_string(joint_names.size()));
    }

    for (int pin_idx = 0; pin_idx < kNumJoints; ++pin_idx)
    {
      const std::string &joint_name = pino_model_.names[2 + pin_idx];
      const auto ros_it = std::find(joint_names.begin(), joint_names.end(), joint_name);
      if (ros_it == joint_names.end())
      {
        throw std::runtime_error("JointState is missing joint: " + joint_name);
      }
      const int ros_idx = static_cast<int>(std::distance(joint_names.begin(), ros_it));
      idx_pin_to_ros_[pin_idx] = ros_idx;
      idx_ros_to_pin_[ros_idx] = pin_idx;
    }

    joint_names_.resize(kNumJoints);
    for (int ros_idx = 0; ros_idx < kNumJoints; ++ros_idx)
    {
      joint_names_[idx_ros_to_pin_[ros_idx]] = joint_names[ros_idx];
    }

    joint_mapping_initialized_ = true;
  }

  void RobotModel::UpdateJointStates(const RobotState &robot)
  {
    loop_dt = robot.loop_dt > 0.0 ? robot.loop_dt : 0.001;

    if (!joint_mapping_initialized_)
    {
      BuildJointMapping(robot.joints.names);
    }

    q_pin = pinocchio::neutral(pino_model_);
    qdot.setZero();
    qddot.setZero();
    q_pin_fixed = pinocchio::neutral(pino_model_fixed_);
    qdot_fixed.setZero();
    q.setZero();
    tau_fb.setZero();

    Eigen::Quaterniond raw_quat = robot.imu.orientation;
    if (raw_quat.norm() == 0.0)
    {
      raw_quat = Eigen::Quaterniond::Identity();
    }
    else
    {
      raw_quat.normalize();
    }

    ori_base_world_.quat = raw_quat;
    ori_base_world_.euler = QuaternionToEuler(raw_quat);
    ori_base_local_.omega = robot.imu.angular_velocity;
    ori_base_local_.acc = robot.imu.linear_acceleration;

    imu_->Update(ori_base_local_, ori_base_world_);

    q.segment(0, 3).setZero();
    q[3] = ori_base_local_.euler[2];
    q[4] = ori_base_local_.euler[1];
    q[5] = ori_base_local_.euler[0];

    q_pin.segment(0, 3).setZero();
    q_pin[3] = ori_base_local_.quat.x();
    q_pin[4] = ori_base_local_.quat.y();
    q_pin[5] = ori_base_local_.quat.z();
    q_pin[6] = ori_base_local_.quat.w();

    qdot.segment(0, 3).setZero();
    qdot.segment(3, 3) = ori_base_local_.omega;
    qddot.segment(0, 3) = ori_base_local_.acc;
    qddot.segment(3, 3).setZero();
    omega_b = ori_base_local_.omega;

    R_WB = QuaternionToRotationMatrix(Eigen::Quaterniond{q_pin[6], q_pin[3], q_pin[4], q_pin[5]});
    R_BW = R_WB.transpose();
    Eigen::Vector3d x_head = Eigen::Vector3d::Zero();
    Eigen::Vector3d y_head = Eigen::Vector3d::Zero();
    Eigen::Vector3d z_head{0, 0, 1};
    x_head[0] = R_WB(0, 0);
    x_head[1] = R_WB(1, 0);
    x_head.normalize();
    y_head = z_head.cross(x_head);
    R_WH.col(0) = x_head;
    R_WH.col(1) = y_head;
    R_WH.col(2) = z_head;
    R_HW = R_WH.transpose();
    R_HB = R_HW * R_WB;

    for (int pin_idx = 0; pin_idx < kNumJoints; ++pin_idx)
    {
      const int ros_idx = idx_pin_to_ros_[pin_idx];

      if (ros_idx < static_cast<int>(robot.joints.positions.size()))
      {
        const double joint_pos = robot.joints.positions[ros_idx];
        q[6 + pin_idx] = joint_pos;
        q_pin[7 + pin_idx] = joint_pos;
        q_pin_fixed[pin_idx] = joint_pos;
      }

      if (ros_idx < static_cast<int>(robot.joints.velocities.size()))
      {
        const double joint_vel = robot.joints.velocities[ros_idx];
        qdot[6 + pin_idx] = joint_vel;
        qdot_fixed[pin_idx] = joint_vel;
      }

      if (ros_idx < static_cast<int>(robot.joints.efforts.size()))
      {
        tau_fb[pin_idx] = robot.joints.efforts[ros_idx];
      }
    }

    joystick_->Update(robot.joy_raw);
  }

  void RobotModel::UpdateModel()
  {
    if (!joint_mapping_initialized_)
    {
      return;
    }

    UpdateKinematic();
    UpdateDynamic();
    UpdateMisc();
  }

  void RobotModel::UpdateKinematic()
  {
    pinocchio::forwardKinematics(pino_model_, pino_data_, q_pin, qdot, qddot);
    pinocchio::updateGlobalPlacements(pino_model_, pino_data_);
    pinocchio::updateFramePlacements(pino_model_, pino_data_);
    pinocchio::computeJointJacobians(pino_model_, pino_data_, q_pin);
    pinocchio::computeJointJacobiansTimeVariation(pino_model_, pino_data_, q_pin,
                                                  qdot);
    pinocchio::centerOfMass(pino_model_, pino_data_, q_pin, qdot);

    pinocchio::forwardKinematics(pino_model_fixed_, pino_data_fixed_, q_pin_fixed,
                                 qdot_fixed);
    pinocchio::computeJointJacobians(pino_model_fixed_, pino_data_fixed_, q_pin_fixed);
  }

  void RobotModel::UpdateDynamic()
  {
    pinocchio::crba(pino_model_, pino_data_, q_pin);
    pinocchio::computeCoriolisMatrix(pino_model_, pino_data_, q_pin, qdot);
    pinocchio::computeGeneralizedGravity(pino_model_, pino_data_, q_pin);

    pino_data_.M.triangularView<Eigen::Lower>() =
        pino_data_.M.transpose().triangularView<Eigen::Lower>();
    M = pino_data_.M;
    if (M.size() > 0)
    {
      M_inverse = M.inverse();
    }
    C = pino_data_.C * qdot;
    G = pino_data_.g;
    mass = pino_data_.mass[0];
  }

  void RobotModel::UpdateMisc() {}

  Eigen::MatrixXd RobotModel::GetJointJ(PinoJoints pino_joint)
  {
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, pino_model_.nv);
    pinocchio::getJointJacobian(pino_model_, pino_data_,
                                pinocchio::JointIndex(pino_joint),
                                pinocchio::LOCAL_WORLD_ALIGNED, J);
    return J;
  }

  Eigen::MatrixXd RobotModel::GetJointJdot(PinoJoints pino_joint)
  {
    Eigen::MatrixXd Jdot = Eigen::MatrixXd::Zero(6, pino_model_.nv);
    pinocchio::getJointJacobianTimeVariation(
        pino_model_, pino_data_, pinocchio::JointIndex(pino_joint),
        pinocchio::LOCAL_WORLD_ALIGNED, Jdot);
    return Jdot;
  }

  Eigen::Vector3d RobotModel::GetJointPlacement(PinoJoints pino_joint)
  {
    return pino_data_.oMi[pinocchio::JointIndex(pino_joint)].translation();
  }

  Eigen::Vector3d RobotModel::GetJointVelocity(PinoJoints pino_joint)
  {
    return (GetJointJ(pino_joint) * qdot).head(3);
  }

  pinocchio::FrameIndex RobotModel::GetFrameId(const std::string &frame_name)
  {
    const auto cache_it = frame_id_cache_.find(frame_name);
    if (cache_it != frame_id_cache_.end())
    {
      return cache_it->second;
    }

    const pinocchio::FrameIndex frame_id = pino_model_.getFrameId(frame_name);
    if (frame_id >= pino_model_.frames.size())
    {
      throw std::runtime_error("Unknown Pinocchio frame: " + frame_name);
    }

    frame_id_cache_[frame_name] = frame_id;
    return frame_id;
  }

  Eigen::MatrixXd RobotModel::GetFrameJ(pinocchio::FrameIndex frame_id)
  {
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, pino_model_.nv);
    pinocchio::getFrameJacobian(pino_model_, pino_data_, frame_id,
                                pinocchio::LOCAL_WORLD_ALIGNED, J);
    return J;
  }

  Eigen::MatrixXd RobotModel::GetFrameJdot(pinocchio::FrameIndex frame_id)
  {
    Eigen::MatrixXd Jdot = Eigen::MatrixXd::Zero(6, pino_model_.nv);
    pinocchio::getFrameJacobianTimeVariation(
        pino_model_, pino_data_, frame_id, pinocchio::LOCAL_WORLD_ALIGNED, Jdot);
    return Jdot;
  }

  Eigen::MatrixXd RobotModel::GetFrameJ(const std::string &frame_name)
  {
    return GetFrameJ(GetFrameId(frame_name));
  }

  Eigen::MatrixXd RobotModel::GetFrameJdot(const std::string &frame_name)
  {
    return GetFrameJdot(GetFrameId(frame_name));
  }

  Eigen::Vector3d RobotModel::GetFramePlacement(pinocchio::FrameIndex frame_id)
  {
    return pino_data_.oMf[frame_id].translation();
  }

  Eigen::Vector3d RobotModel::GetFramePlacement(const std::string &frame_name)
  {
    return GetFramePlacement(GetFrameId(frame_name));
  }

  Eigen::Vector3d RobotModel::GetFrameVelocity(pinocchio::FrameIndex frame_id)
  {
    return (GetFrameJ(frame_id) * qdot).head(3);
  }

  Eigen::Vector3d RobotModel::GetFrameVelocity(const std::string &frame_name)
  {
    return GetFrameVelocity(GetFrameId(frame_name));
  }

} // namespace robo
