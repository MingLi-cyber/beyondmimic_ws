/**
 * @file wander_runner.cc
 * @brief Wander policy runner.
 *
 * This runner is policy-only: once entered, it immediately starts policy tracking
 * using the configured reference trajectory and MNN policy.
 */

#include "wander/wander_runner.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <glog/logging.h>

#include "math/rotation_matrix.h"

namespace runner {

void WanderRunner::SetupContext() { data_store_->parallel_by_classic_parser.store(false); }

void WanderRunner::TeardownContext() {}

bool WanderRunner::Enter() {
  if (!param_tag_.empty()) {
    param_ = data::ParamManager::create<data::WanderParam>(param_tag_);
  }
  if (!param_) {
    LOG(ERROR) << "[WanderRunner::Enter] Failed to create param";
    return false;
  }
  if (runner_period_ <= 0.0) {
    LOG(ERROR) << "[WanderRunner::Enter] Invalid runner period: " << runner_period_;
    return false;
  }

  joint_kp_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  joint_kd_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  default_joint_q_ = std::make_shared<Eigen::VectorXd>(Eigen::VectorXd::Zero(model_param_->num_total_joints));

  policy2deploy_joint_idx_ = std::make_shared<Eigen::VectorXi>(Eigen::VectorXi::Zero(param_->num_actions));
  for (size_t i = 0; i < param_->joint_names.size(); ++i) {
    int deploy_idx = model_param_->joint_id_in_total_limb.at(param_->joint_names[i]);
    (*policy2deploy_joint_idx_)(static_cast<int>(i)) = deploy_idx;
  }

  joint_kp_(*policy2deploy_joint_idx_) = param_->joint_stiffness;
  joint_kd_(*policy2deploy_joint_idx_) = param_->joint_damping;
  (*default_joint_q_)(*policy2deploy_joint_idx_) = param_->default_joint_pos;
  action_scale_ = param_->action_scale;

  std::string policy_path =
      common::PathJoin(common::GlobalPathManager::GetInstance().GetConfigPath(), param_->policy_file);
  mlp_net_ = std::make_unique<math::MNNModel>(policy_path);
  if (!mlp_net_) {
    LOG(ERROR) << "[WanderRunner::Enter] Failed to load policy model";
    return false;
  }

  int total_obs_dim = ComputeTotalObservationDim();
  if (total_obs_dim != 129) {
    LOG(ERROR) << "[WanderRunner::Enter] Wander observation dimension mismatch. Expected 129, got " << total_obs_dim;
    return false;
  }
  mlp_net_observation_vec_.setZero(total_obs_dim);
  mlp_net_action_ = std::make_shared<Eigen::VectorXd>(Eigen::VectorXd::Zero(param_->num_actions));
  initHistoryBuffers();

  std::string traj_path =
      common::PathJoin(common::GlobalPathManager::GetInstance().GetConfigPath(), param_->trajectory_file_npz);
  trajectory_npz_ = cnpy::npz_load(traj_path);
  if (trajectory_npz_.count("joint_pos") == 0 || trajectory_npz_.count("joint_vel") == 0 ||
      trajectory_npz_.count("body_quat_w") == 0) {
    LOG(ERROR) << "[WanderRunner::Enter] trajectory_file_npz must contain joint_pos, joint_vel, "
                  "and body_quat_w";
    return false;
  }
  ref_joint_pos_all_ = std::make_shared<const Eigen::MatrixXd>(npyFloatToMatrixXd(trajectory_npz_.at("joint_pos")));
  ref_joint_vel_all_ = std::make_shared<const Eigen::MatrixXd>(npyFloatToMatrixXd(trajectory_npz_.at("joint_vel")));
  ref_body_quat_w_all_ =
      std::make_shared<const Eigen::MatrixXd>(npyFloatToMatrixXd(trajectory_npz_.at("body_quat_w")));
  if (ref_joint_pos_all_->rows() == 0 || ref_joint_vel_all_->rows() == 0 || ref_body_quat_w_all_->rows() == 0) {
    LOG(ERROR) << "[WanderRunner::Enter] Trajectory arrays must not be empty";
    return false;
  }

  if (ref_joint_pos_all_->cols() != param_->num_actions || ref_joint_vel_all_->cols() != param_->num_actions) {
    LOG(ERROR) << "[WanderRunner::Enter] Trajectory joint dimensions do not match num_actions=" << param_->num_actions;
    return false;
  }
  if (ref_body_quat_w_all_->cols() != 4) {
    LOG(ERROR) << "[WanderRunner::Enter] body_quat_w must have 4 columns (wxyz)";
    return false;
  }
  if (ref_joint_vel_all_->rows() != ref_joint_pos_all_->rows() ||
      ref_body_quat_w_all_->rows() != ref_joint_pos_all_->rows()) {
    LOG(ERROR) << "[WanderRunner::Enter] Trajectory arrays must have the same frame count";
    return false;
  }
  max_policy_step_ = ref_joint_pos_all_->rows() - 1;

  fillObsContextConstantPart();

  updateYawAlignmentForPolicyStart();
  is_first_policy_observation_ = true;
  policy_step_ = 0;
  mlp_net_action_->setZero();

  q_real_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  qd_real_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  data_store_->joint_info.GetState(data::JointInfoType::kPosition, q_real_);
  q_des_ = q_real_;
  qd_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  tau_ff_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  GetMutableOutput().Reset();
  GetMutableOutput().SetCommand(q_des_, qd_des_, joint_kp_, joint_kd_, tau_ff_des_);

  LOG(INFO) << "[WanderRunner::Enter] Done, obs_dim=" << total_obs_dim << ", actions=" << param_->num_actions
            << ", frames=" << ref_joint_pos_all_->rows() << ".";
  return true;
}

void WanderRunner::fillObsContextConstantPart() {
  obs_ctx_.data_store = data_store_;
  obs_ctx_.ref_joint_pos_all = ref_joint_pos_all_;
  obs_ctx_.ref_joint_vel_all = ref_joint_vel_all_;
  obs_ctx_.ref_body_quat_w_all = ref_body_quat_w_all_;
  obs_ctx_.num_actions = param_->num_actions;
  obs_ctx_.default_joint_q = default_joint_q_;
  obs_ctx_.policy2deploy_joint_idx = policy2deploy_joint_idx_;
  obs_ctx_.actions = mlp_net_action_;
  obs_ctx_.future_cmd_step = 0;
}

void WanderRunner::Run() {
  CalculateObservation();
  CalculateMotorCommand();
  SendMotorCommand();
  policy_step_ = std::min(policy_step_ + 1, max_policy_step_);
}

void WanderRunner::CalculateObservation() {
  obs_ctx_.policy_step = policy_step_;

  int output_offset = 0;
  for (size_t i = 0; i < param_->observation_names.size(); ++i) {
    const std::string& obs_name = param_->observation_names[i];
    Eigen::VectorXd single = wander_obs::GetObservation(obs_name, obs_ctx_);

    Eigen::MatrixXd& buf = observation_history_buffers_[i];
    const int hist_len = static_cast<int>(buf.cols());
    if (is_first_policy_observation_) {
      buf.colwise() = single;
    } else {
      if (hist_len > 1) {
        buf.leftCols(hist_len - 1) = buf.rightCols(hist_len - 1).eval();
      }
      buf.rightCols(1) = single;
    }

    mlp_net_observation_vec_.segment(output_offset, buf.size()) =
        Eigen::Map<const Eigen::VectorXd>(buf.data(), buf.size());
    output_offset += buf.size();
  }

  if (is_first_policy_observation_) {
    is_first_policy_observation_ = false;
  }
}

void WanderRunner::updateYawAlignmentForPolicyStart() {
  Eigen::Matrix3d R_local = math::RotationMatrixd(data_store_->imu_info.Get()->quaternion).matrix();

  Eigen::Quaterniond ref_anchor_ori_quat_w((*ref_body_quat_w_all_)(0, 0), (*ref_body_quat_w_all_)(0, 1),
                                           (*ref_body_quat_w_all_)(0, 2), (*ref_body_quat_w_all_)(0, 3));
  Eigen::Matrix3d ref_anchor_ori_rot_w = math::RotationMatrixd(ref_anchor_ori_quat_w).matrix();

  double ref_yaw = std::atan2(ref_anchor_ori_rot_w(1, 0), ref_anchor_ori_rot_w(0, 0));
  double body_yaw = std::atan2(R_local(1, 0), R_local(0, 0));

  ref_init_yaw_rot_ = Eigen::AngleAxisd(ref_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  body_init_yaw_rot_ = Eigen::AngleAxisd(body_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  obs_ctx_.ref_init_yaw_rot = ref_init_yaw_rot_;
  obs_ctx_.body_init_yaw_rot = body_init_yaw_rot_;
}

void WanderRunner::CalculateMotorCommand() {
  data_store_->joint_info.GetState(data::JointInfoType::kPosition, q_real_);
  data_store_->joint_info.GetState(data::JointInfoType::kVelocity, qd_real_);

  const Eigen::VectorXd inferred_action = (mlp_net_->Inference(mlp_net_observation_vec_.cast<float>())).cast<double>();
  if (inferred_action.size() != param_->num_actions) {
    LOG_EVERY_N(ERROR, 200) << "[WanderRunner::CalculateMotorCommand] Policy output dim mismatch: got "
                            << inferred_action.size() << ", expected " << param_->num_actions
                            << ". This usually indicates model output tensor mismatch.";
    mlp_net_action_->setZero();
    const int copy_dim = std::min<int>(inferred_action.size(), param_->num_actions);
    if (copy_dim > 0) {
      mlp_net_action_->head(copy_dim) = inferred_action.head(copy_dim);
    }
  } else {
    *mlp_net_action_ = inferred_action;
  }

  const int ref_step = std::min(policy_step_, max_policy_step_);
  const Eigen::VectorXd ref_joint_pos = ref_joint_pos_all_->row(ref_step);
  const Eigen::VectorXd scaled_action = mlp_net_action_->cwiseProduct(action_scale_);

  q_des_ = *default_joint_q_;
  if (param_->resident_control) {
    // Residual tracking mode: q_des = q_ref + scaled_action.
    q_des_(*policy2deploy_joint_idx_) = ref_joint_pos + scaled_action;
  } else {
    // Direct policy mode: q_des = q_default + scaled_action.
    q_des_(*policy2deploy_joint_idx_) += scaled_action;
  }
  qd_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
}

void WanderRunner::SendMotorCommand() {
  tau_ff_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  GetMutableOutput().SetCommand(q_des_, qd_des_, joint_kp_, joint_kd_, tau_ff_des_);
}

TransitionState WanderRunner::TryExit() { return TransitionState::kCompleted; }

bool WanderRunner::Exit() { return true; }

void WanderRunner::End() {}

void WanderRunner::initHistoryBuffers() {
  observation_history_buffers_.clear();
  observation_history_buffers_.reserve(param_->observation_names.size());
  for (size_t i = 0; i < param_->observation_names.size(); ++i) {
    int dim = GetObservationDim(param_->observation_names[i]);
    int hist_len = (i < param_->observation_history_lengths.size()) ? param_->observation_history_lengths[i] : 1;
    observation_history_buffers_.emplace_back(dim, hist_len);
    observation_history_buffers_.back().setZero();
  }
}

Eigen::MatrixXd WanderRunner::npyFloatToMatrixXd(const cnpy::NpyArray& npy_array, int row_index) {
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

int WanderRunner::GetObservationDim(const std::string& name) const {
  return wander_obs::GetObservationDim(name, param_->num_actions);
}

int WanderRunner::ComputeTotalObservationDim() const {
  int total = 0;
  for (size_t i = 0; i < param_->observation_names.size(); ++i) {
    int hist_len = (i < param_->observation_history_lengths.size()) ? param_->observation_history_lengths[i] : 1;
    total += GetObservationDim(param_->observation_names[i]) * hist_len;
  }
  return total;
}

}  // namespace runner
