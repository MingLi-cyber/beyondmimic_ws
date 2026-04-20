#include "ready/ready_runner.h"

#include <algorithm>
#include <stdexcept>

#include <glog/logging.h>

#include "math/interpolation.h"
#include "parameter/global_config_initializer.h"

namespace runner {

void ReadyRunner::SetupContext() { data_store_->parallel_by_classic_parser.store(true); }

void ReadyRunner::TeardownContext() {}

bool ReadyRunner::Enter() {
  if (!param_tag_.empty()) {
    param_ = data::ParamManager::create<data::ReadyParam>(param_tag_);
  }
  if (!param_) {
    LOG(ERROR) << "[ReadyRunner::Enter] Failed to create param";
    return false;
  }

  q_init_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  data_store_->joint_info.GetState(data::JointInfoType::kPosition, q_init_);

  policy2deploy_joint_idx_ = std::make_shared<Eigen::VectorXi>(Eigen::VectorXi::Zero(param_->num_actions));
  for (size_t i = 0; i < param_->joint_names.size(); ++i) {
    int deploy_idx = model_param_->joint_id_in_total_limb.at(param_->joint_names[i]);
    (*policy2deploy_joint_idx_)(static_cast<int>(i)) = deploy_idx;
  }

  std::string traj_path =
      common::PathJoin(common::GlobalPathManager::GetInstance().GetConfigPath(), param_->trajectory_file_npz);
  cnpy::npz_t trajectory_npz = cnpy::npz_load(traj_path);
  if (trajectory_npz.count("joint_pos") == 0) {
    LOG(ERROR) << "[ReadyRunner::Enter] trajectory_file_npz must contain joint_pos";
    return false;
  }

  Eigen::MatrixXd ref_joint_pos_all = npyFloatToMatrixXd(trajectory_npz.at("joint_pos"));
  if (ref_joint_pos_all.rows() == 0) {
    LOG(ERROR) << "[ReadyRunner::Enter] joint_pos array must not be empty";
    return false;
  }
  if (ref_joint_pos_all.cols() != param_->num_actions) {
    LOG(ERROR) << "[ReadyRunner::Enter] joint_pos columns " << ref_joint_pos_all.cols()
               << " do not match num_actions=" << param_->num_actions;
    return false;
  }
  if (param_->joint_stiffness.size() != param_->num_actions || param_->joint_damping.size() != param_->num_actions) {
    LOG(ERROR) << "[ReadyRunner::Enter] joint_stiffness/joint_damping size mismatch, expected "
               << param_->num_actions << " entries.";
    return false;
  }

  q_goal_ = q_init_;
  q_goal_(*policy2deploy_joint_idx_) = ref_joint_pos_all.row(0);

  kp_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  kd_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  kp_(*policy2deploy_joint_idx_) = param_->joint_stiffness;
  kd_(*policy2deploy_joint_idx_) = param_->joint_damping;

  duration_ = param_->duration;
  iter_ = 0;

  tau_ff_cmd_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);

  if (!common::IsInMujoco() && !CheckJointPositionBias()) {
    auto gamepad_info = data_store_->gamepad_info.Get();
    constexpr double kGamepadThreshold = 0.8;
    if (global_options_param_->strict_motion_check == false && gamepad_info->LT > kGamepadThreshold) {
      LOG(INFO) << "Strict motion check is disabled, force ready";
      q_cmd_ = q_init_;
      qd_cmd_ = Eigen::VectorXd::Zero(q_init_.size());
      GetMutableOutput().SetCommand(q_cmd_, qd_cmd_, kp_, kd_, tau_ff_cmd_);
      return true;
    }
    return false;
  }

  q_cmd_ = q_init_;
  qd_cmd_ = Eigen::VectorXd::Zero(q_init_.size());
  GetMutableOutput().SetCommand(q_cmd_, qd_cmd_, kp_, kd_, tau_ff_cmd_);

  return true;
}

bool ReadyRunner::CheckJointPositionBias() {
  static constexpr double kJointPositionBiasThreshold = 2.0;
  double threshold = param_->initial_joint_position_bias_threshold.value_or(kJointPositionBiasThreshold);

  Eigen::VectorXd q_init_bias = q_init_ - q_goal_;
  auto large_bias = (q_init_bias.array().abs() > threshold).matrix();
  if (large_bias.any()) {
    LOG(WARNING) << "Joint position bias exceeds threshold (" << threshold << ") at joints: ";
    for (int i = 0; i < model_param_->num_total_joints; ++i) {
      if (large_bias(i)) {
        LOG(WARNING) << "Joint [" << model_param_->GetJointNameByJointId(i) << "]: bias = " << q_init_bias[i];
      }
    }
    return false;
  }

  return true;
}

void ReadyRunner::Run() {
  data_store_->reference_contact_signal_info->SetAllLegContactSignal();
  data_store_->reference_contact_signal_info->SetAllArmNonContactSignal();

  double phase = std::min(static_cast<double>(iter_) * runner_period_, duration_);
  math::QuinticInterpolate(q_init_, q_goal_, duration_, phase, q_cmd_, qd_cmd_);
  GetMutableOutput().SetCommand(q_cmd_, qd_cmd_, kp_, kd_, tau_ff_cmd_);

  ++iter_;
}

TransitionState ReadyRunner::TryExit() { return TransitionState::kCompleted; }

bool ReadyRunner::Exit() { return true; }

void ReadyRunner::End() {}

Eigen::MatrixXd ReadyRunner::npyFloatToMatrixXd(const cnpy::NpyArray& npy_array, int row_index) {
  const std::vector<size_t>& shape = npy_array.shape;
  const float* data = npy_array.data<float>();
  if (shape.size() == 2) {
    size_t rows = shape[0], cols = shape[1];
    Eigen::MatrixXd mat(rows, cols);
    for (size_t i = 0; i < rows; ++i) {
      for (size_t j = 0; j < cols; ++j) {
        mat(i, j) = static_cast<double>(data[i * cols + j]);
      }
    }
    return mat;
  }
  if (shape.size() == 3) {
    size_t dim0 = shape[0], dim1 = shape[1], dim2 = shape[2];
    if (row_index < 0 || static_cast<size_t>(row_index) >= dim1) {
      throw std::runtime_error("Invalid row_index: " + std::to_string(row_index));
    }
    Eigen::MatrixXd mat(dim0, dim2);
    for (size_t d0 = 0; d0 < dim0; ++d0) {
      for (size_t d2 = 0; d2 < dim2; ++d2) {
        mat(d0, d2) = static_cast<double>(data[d0 * (dim1 * dim2) + row_index * dim2 + d2]);
      }
    }
    return mat;
  }
  throw std::runtime_error("Unsupported array dimension: " + std::to_string(shape.size()));
}

}  // namespace runner
