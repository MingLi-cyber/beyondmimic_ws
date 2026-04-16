#include "pm01_mujoco_wse_real/wse_obs_registry.h"

#include <glog/logging.h>
#include <functional>
#include <unordered_map>

#include "data_store/data_store.h"
#include "math/roll_pitch_yaw.h"
#include "math/rotation_matrix.h"

namespace pm01_wse_obs {

namespace {

struct ObsEntry {
  std::function<int(int num_actions)> get_dim;
  std::function<Eigen::VectorXd(const ObsContext&)> get_value;
};

static void ComputeImuInBody(const ObsContext& ctx, Eigen::Matrix3d* R_real, Eigen::Vector3d* w_real) {
  if (!ctx.data_store || !R_real || !w_real) return;

  Eigen::Matrix3d R_install = math::RotationMatrixd(math::RollPitchYawd(ctx.imu_install_bias)).matrix();
  Eigen::Matrix3d R_local = math::RotationMatrixd(ctx.data_store->imu_info.Get()->quaternion).matrix();
  *R_real = R_local * R_install.transpose();
  *w_real = R_real->transpose() * R_local * ctx.data_store->imu_info.Get()->angular_velocity;
}

std::unordered_map<std::string, ObsEntry>& GetRegistry() {
  static std::unordered_map<std::string, ObsEntry> registry;

  if (registry.empty()) {
    registry["command"] = {
        [](int na) { return 2 * na; },
        [](const ObsContext& ctx) {
          if (!ctx.ref_joint_pos_all || !ctx.ref_joint_vel_all) {
            LOG(ERROR) << "[obs:command] ref_joint_pos_all or ref_joint_vel_all is null";
            return Eigen::VectorXd();
          }
          int r = ctx.ref_joint_pos_all->rows();
          int step = r > 0 ? std::min(ctx.policy_step + ctx.future_cmd_step, r - 1) : 0;
          Eigen::VectorXd ref_pos = ctx.ref_joint_pos_all->row(step);
          Eigen::VectorXd ref_vel = ctx.ref_joint_vel_all->row(step);
          Eigen::VectorXd cmd(ref_pos.size() + ref_vel.size());
          cmd << ref_pos, ref_vel;
          return cmd;
        },
    };

    registry["motion_anchor_ori_b"] = {
        [](int) { return 6; },
        [](const ObsContext& ctx) {
          if (!ctx.ref_body_quat_w_all || ctx.ref_body_quat_w_all->rows() == 0) {
            LOG(ERROR) << "[obs:motion_anchor_ori_b] ref_body_quat_w_all is null or empty";
            return Eigen::VectorXd();
          }
          int r = ctx.ref_body_quat_w_all->rows();
          int step = std::min(ctx.policy_step, r - 1);
          Eigen::Quaterniond ref_quat_w((*ctx.ref_body_quat_w_all)(step, 0), (*ctx.ref_body_quat_w_all)(step, 1),
                                        (*ctx.ref_body_quat_w_all)(step, 2), (*ctx.ref_body_quat_w_all)(step, 3));
          Eigen::Matrix3d ref_anchor_ori_rot_w = math::RotationMatrixd(ref_quat_w).matrix();

          Eigen::Matrix3d R_real;
          Eigen::Vector3d w_unused;
          ComputeImuInBody(ctx, &R_real, &w_unused);

          Eigen::Matrix3d ref_aligned = ctx.ref_init_yaw_rot.transpose() * ref_anchor_ori_rot_w;
          Eigen::Matrix3d body_aligned = ctx.body_init_yaw_rot.transpose() * R_real;
          Eigen::Matrix3d anchor_ori_rot_b = body_aligned.transpose() * ref_aligned;
          Eigen::VectorXd out(6);
          out = anchor_ori_rot_b.leftCols(2).reshaped<Eigen::RowMajor>();
          return out;
        },
    };

    registry["base_ang_vel"] = {
        [](int) { return 3; },
        [](const ObsContext& ctx) {
          Eigen::Matrix3d R_real;
          Eigen::Vector3d w_real;
          ComputeImuInBody(ctx, &R_real, &w_real);
          return w_real;
        },
    };

    registry["joint_pos"] = {
        [](int na) { return na; },
        [](const ObsContext& ctx) -> Eigen::VectorXd {
          if (!ctx.data_store || !ctx.default_joint_q || !ctx.policy2deploy_joint_idx) {
            LOG(ERROR) << "[obs:joint_pos] data_store/default_joint_q/policy2deploy_joint_idx is null";
            return Eigen::VectorXd();
          }
          int n = ctx.data_store->model_param->num_total_joints;
          Eigen::VectorXd q_real(n);
          ctx.data_store->joint_info.GetState(data::JointInfoType::kPosition, q_real);
          Eigen::VectorXd upper_limit(n), lower_limit(n);
          ctx.data_store->joint_info.GetUpperPositionLimit(upper_limit);
          ctx.data_store->joint_info.GetLowerPositionLimit(lower_limit);
          q_real = q_real.cwiseMax(lower_limit).cwiseMin(upper_limit);
          Eigen::VectorXd out(ctx.policy2deploy_joint_idx->size());
          out = (q_real - *ctx.default_joint_q)(*ctx.policy2deploy_joint_idx);
          return out;
        },
    };

    registry["joint_vel"] = {
        [](int na) { return na; },
        [](const ObsContext& ctx) -> Eigen::VectorXd {
          if (!ctx.data_store || !ctx.policy2deploy_joint_idx) {
            LOG(ERROR) << "[obs:joint_vel] data_store or policy2deploy_joint_idx is null";
            return Eigen::VectorXd();
          }
          int n = ctx.data_store->model_param->num_total_joints;
          Eigen::VectorXd qd_real(n);
          ctx.data_store->joint_info.GetState(data::JointInfoType::kVelocity, qd_real);
          Eigen::VectorXd out(ctx.policy2deploy_joint_idx->size());
          out = qd_real(*ctx.policy2deploy_joint_idx);
          return out;
        },
    };

    registry["actions"] = {
        [](int na) { return na; },
        [](const ObsContext& ctx) {
          if (!ctx.actions) {
            LOG(ERROR) << "[obs:actions] actions is null";
            return Eigen::VectorXd();
          }
          return *ctx.actions;
        },
    };
  }

  return registry;
}

}  // namespace

int GetObservationDim(const std::string& name, int num_actions) {
  auto& reg = GetRegistry();
  auto it = reg.find(name);
  if (it == reg.end()) {
    LOG(ERROR) << "[GetObservationDim] Unknown observation: " << name;
    return 0;
  }
  return it->second.get_dim(num_actions);
}

Eigen::VectorXd GetObservation(const std::string& name, const ObsContext& ctx) {
  auto& reg = GetRegistry();
  auto it = reg.find(name);
  if (it == reg.end()) {
    LOG(ERROR) << "[GetObservation] Unknown observation: " << name;
    return Eigen::VectorXd();
  }
  Eigen::VectorXd result = it->second.get_value(ctx);
  if (result.size() == 0) {
    LOG(WARNING) << "[GetObservation] " << name << " returned empty vector";
  }
  return result;
}

}  // namespace pm01_wse_obs
