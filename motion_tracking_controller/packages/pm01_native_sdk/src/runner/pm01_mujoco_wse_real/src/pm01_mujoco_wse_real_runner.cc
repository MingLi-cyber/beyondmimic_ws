/**
 * @file pm01_mujoco_wse_real_runner.cc
 * @brief PM01 real-robot WSE tracking runner with task-local startup alignment.
 *
 * This runner is the real-robot counterpart of the MuJoCo WSE player. Before policy
 * tracking starts, it first interpolates from the current pd_stand pose to the first
 * frame of the reference motion, then holds that first frame briefly, and only then
 * hands control over to the residual tracking policy.
 */

#include "pm01_mujoco_wse_real/pm01_mujoco_wse_real_runner.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <glog/logging.h>

#include "math/interpolation.h"
#include "math/rotation_matrix.h"

namespace runner {

void Pm01MujocoWseRealRunner::SetupContext() { data_store_->parallel_by_classic_parser.store(false); }

void Pm01MujocoWseRealRunner::TeardownContext() {}

bool Pm01MujocoWseRealRunner::Enter() {
  if (!param_tag_.empty()) {
    param_ = data::ParamManager::create<data::Pm01MujocoWseRealParam>(param_tag_);
  }
  if (!param_) {
    LOG(ERROR) << "[Pm01MujocoWseRealRunner::Enter] Failed to create param";
    return false;
  }
  if (runner_period_ <= 0.0) {
    LOG(ERROR) << "[Pm01MujocoWseRealRunner::Enter] Invalid runner period: " << runner_period_;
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

  if (!param_->resident_control) {
    LOG(WARNING) << "[Pm01MujocoWseRealRunner::Enter] resident_control=false in config is ignored. "
                    "This runner always uses ref_joint_pos + action_scale * action.";
  }

  std::string policy_path =
      common::PathJoin(common::GlobalPathManager::GetInstance().GetConfigPath(), param_->policy_file);
  mlp_net_ = std::make_unique<math::MNNModel>(policy_path);
  if (!mlp_net_) {
    LOG(ERROR) << "[Pm01MujocoWseRealRunner::Enter] Failed to load policy model";
    return false;
  }

  int total_obs_dim = ComputeTotalObservationDim();
  if (total_obs_dim != 129) {
    LOG(ERROR) << "[Pm01MujocoWseRealRunner::Enter] WSE observation dimension mismatch. Expected 129, got "
               << total_obs_dim;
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
    LOG(ERROR) << "[Pm01MujocoWseRealRunner::Enter] trajectory_file_npz must contain joint_pos, joint_vel, "
                  "and body_quat_w";
    return false;
  }
  ref_joint_pos_all_ = std::make_shared<const Eigen::MatrixXd>(npyFloatToMatrixXd(trajectory_npz_.at("joint_pos")));
  ref_joint_vel_all_ = std::make_shared<const Eigen::MatrixXd>(npyFloatToMatrixXd(trajectory_npz_.at("joint_vel")));
  ref_body_quat_w_all_ =
      std::make_shared<const Eigen::MatrixXd>(npyFloatToMatrixXd(trajectory_npz_.at("body_quat_w")));
  if (ref_joint_pos_all_->rows() == 0 || ref_joint_vel_all_->rows() == 0 || ref_body_quat_w_all_->rows() == 0) {
    LOG(ERROR) << "[Pm01MujocoWseRealRunner::Enter] Trajectory arrays must not be empty";
    return false;
  }

  if (ref_joint_pos_all_->cols() != param_->num_actions || ref_joint_vel_all_->cols() != param_->num_actions) {
    LOG(ERROR) << "[Pm01MujocoWseRealRunner::Enter] Trajectory joint dimensions do not match num_actions="
               << param_->num_actions;
    return false;
  }
  if (ref_body_quat_w_all_->cols() != 4) {
    LOG(ERROR) << "[Pm01MujocoWseRealRunner::Enter] body_quat_w must have 4 columns (wxyz)";
    return false;
  }
  if (ref_joint_vel_all_->rows() != ref_joint_pos_all_->rows() || ref_body_quat_w_all_->rows() != ref_joint_pos_all_->rows()) {
    LOG(ERROR) << "[Pm01MujocoWseRealRunner::Enter] Trajectory arrays must have the same frame count";
    return false;
  }
  max_policy_step_ = ref_joint_pos_all_->rows() - 1;

  fillObsContextConstantPart();

  is_first_policy_observation_ = true;
  policy_step_ = 0;
  stage_ = Stage::kAlignToReferenceFirstFrame;
  align_iter_ = 0;
  alignment_duration_ = param_->alignment_duration;
  hold_iterations_remaining_ =
      std::max(0, static_cast<int>(std::round(param_->startup_reference_hold_duration / runner_period_)));

  q_init_align_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  data_store_->joint_info.GetState(data::JointInfoType::kPosition, q_init_align_);
  q_goal_align_ = q_init_align_;
  const Eigen::VectorXd ref_first_joint_pos = ref_joint_pos_all_->row(0);
  q_goal_align_(*policy2deploy_joint_idx_) = ref_first_joint_pos;
  LogAlignmentBiasWarning();

  q_real_ = q_init_align_;
  qd_real_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  q_des_ = q_init_align_;
  qd_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  tau_ff_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  GetMutableOutput().Reset();
  GetMutableOutput().SetCommand(q_des_, qd_des_, joint_kp_, joint_kd_, tau_ff_des_);

  LOG(INFO) << "[Pm01MujocoWseRealRunner::Enter] Done, obs_dim=" << total_obs_dim
            << ", actions=" << param_->num_actions << ", frames=" << ref_joint_pos_all_->rows()
            << ", alignment_duration=" << alignment_duration_
            << ", hold_duration=" << param_->startup_reference_hold_duration;
  return true;
}

void Pm01MujocoWseRealRunner::fillObsContextConstantPart() {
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

void Pm01MujocoWseRealRunner::Run() {
  switch (stage_) {
    case Stage::kAlignToReferenceFirstFrame:
      RunAlignmentStage();
      break;
    case Stage::kHoldReferenceFirstFrame:
      RunHoldStage();
      break;
    case Stage::kPolicyTracking:
      CalculateObservation();
      CalculateMotorCommand();
      SendMotorCommand();
      policy_step_ = std::min(policy_step_ + 1, max_policy_step_);
      break;
  }
}

void Pm01MujocoWseRealRunner::RunAlignmentStage() {
  if (alignment_duration_ <= 1e-9) {
    q_des_ = q_goal_align_;
    qd_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  } else {
    double phase = std::min(static_cast<double>(align_iter_) * runner_period_, alignment_duration_);
    math::QuinticInterpolate(q_init_align_, q_goal_align_, alignment_duration_, phase, q_des_, qd_des_);
  }

  SendMotorCommand();
  ++align_iter_;

  if (alignment_duration_ <= 1e-9 || static_cast<double>(align_iter_) * runner_period_ > alignment_duration_) {
    q_des_ = q_goal_align_;
    qd_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
    if (hold_iterations_remaining_ > 0) {
      stage_ = Stage::kHoldReferenceFirstFrame;
    } else {
      StartPolicyTracking();
    }
  }
}

void Pm01MujocoWseRealRunner::RunHoldStage() {
  q_des_ = q_goal_align_;
  qd_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  SendMotorCommand();

  if (hold_iterations_remaining_ > 0) {
    --hold_iterations_remaining_;
  }
  if (hold_iterations_remaining_ == 0) {
    StartPolicyTracking();
  }
}

void Pm01MujocoWseRealRunner::StartPolicyTracking() {
  if (stage_ == Stage::kPolicyTracking) {
    return;
  }
  updateYawAlignmentForPolicyStart();
  is_first_policy_observation_ = true;
  policy_step_ = 0;
  mlp_net_action_->setZero();
  stage_ = Stage::kPolicyTracking;
}

void Pm01MujocoWseRealRunner::CalculateObservation() {
  obs_ctx_.policy_step = policy_step_;

  int output_offset = 0;
  for (size_t i = 0; i < param_->observation_names.size(); ++i) {
    const std::string& obs_name = param_->observation_names[i];
    Eigen::VectorXd single = pm01_wse_obs::GetObservation(obs_name, obs_ctx_);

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

void Pm01MujocoWseRealRunner::updateYawAlignmentForPolicyStart() {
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

void Pm01MujocoWseRealRunner::CalculateMotorCommand() {
  data_store_->joint_info.GetState(data::JointInfoType::kPosition, q_real_);
  data_store_->joint_info.GetState(data::JointInfoType::kVelocity, qd_real_);

  *mlp_net_action_ = (mlp_net_->Inference(mlp_net_observation_vec_.cast<float>())).cast<double>();

  const int ref_step = std::min(policy_step_, max_policy_step_);
  const Eigen::VectorXd ref_joint_pos = ref_joint_pos_all_->row(ref_step);
  const Eigen::VectorXd scaled_action = mlp_net_action_->cwiseProduct(action_scale_);

  q_des_ = *default_joint_q_;
  q_des_(*policy2deploy_joint_idx_) = ref_joint_pos + scaled_action;
  qd_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
}

void Pm01MujocoWseRealRunner::SendMotorCommand() {
  tau_ff_des_ = Eigen::VectorXd::Zero(model_param_->num_total_joints);
  GetMutableOutput().SetCommand(q_des_, qd_des_, joint_kp_, joint_kd_, tau_ff_des_);
}

TransitionState Pm01MujocoWseRealRunner::TryExit() { return TransitionState::kCompleted; }

bool Pm01MujocoWseRealRunner::Exit() { return true; }

void Pm01MujocoWseRealRunner::End() {}

void Pm01MujocoWseRealRunner::initHistoryBuffers() {
  observation_history_buffers_.clear();
  observation_history_buffers_.reserve(param_->observation_names.size());
  for (size_t i = 0; i < param_->observation_names.size(); ++i) {
    int dim = GetObservationDim(param_->observation_names[i]);
    int hist_len = (i < param_->observation_history_lengths.size()) ? param_->observation_history_lengths[i] : 1;
    observation_history_buffers_.emplace_back(dim, hist_len);
    observation_history_buffers_.back().setZero();
  }
}

void Pm01MujocoWseRealRunner::LogAlignmentBiasWarning() const {
  Eigen::VectorXd q_init_bias = q_init_align_ - q_goal_align_;
  double threshold = param_->alignment_bias_threshold;
  double max_abs_bias = q_init_bias.array().abs().maxCoeff();
  if (max_abs_bias <= threshold) {
    return;
  }

  LOG(WARNING) << "[Pm01MujocoWseRealRunner::Enter] Alignment joint bias is large: max |q_init-q_goal| = "
               << max_abs_bias << " rad > threshold " << threshold << " rad. Continue anyway.";
  for (int i = 0; i < model_param_->num_total_joints; ++i) {
    if (std::abs(q_init_bias(i)) > threshold) {
      LOG(WARNING) << "Joint [" << model_param_->GetJointNameByJointId(i) << "]: bias = " << q_init_bias(i);
    }
  }
}

Eigen::MatrixXd Pm01MujocoWseRealRunner::npyFloatToMatrixXd(const cnpy::NpyArray& npy_array, int row_index) {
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

int Pm01MujocoWseRealRunner::GetObservationDim(const std::string& name) const {
  return pm01_wse_obs::GetObservationDim(name, param_->num_actions);
}

int Pm01MujocoWseRealRunner::ComputeTotalObservationDim() const {
  int total = 0;
  for (size_t i = 0; i < param_->observation_names.size(); ++i) {
    int hist_len = (i < param_->observation_history_lengths.size()) ? param_->observation_history_lengths[i] : 1;
    total += GetObservationDim(param_->observation_names[i]) * hist_len;
  }
  return total;
}

}  // namespace runner
