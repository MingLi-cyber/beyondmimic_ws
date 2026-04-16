#pragma once

#include <Eigen/Dense>
#include <memory>
#include <string>
#include <vector>

#include "data_store/data_store.h"

namespace pm01_wse_obs {

struct ObsContext {
  std::shared_ptr<data::DataStore> data_store = nullptr;

  std::shared_ptr<const Eigen::MatrixXd> ref_joint_pos_all = nullptr;
  std::shared_ptr<const Eigen::MatrixXd> ref_joint_vel_all = nullptr;
  std::shared_ptr<const Eigen::MatrixXd> ref_body_quat_w_all = nullptr;
  int policy_step = 0;

  int num_actions = 0;
  std::shared_ptr<Eigen::VectorXd> default_joint_q = nullptr;
  std::shared_ptr<Eigen::VectorXi> policy2deploy_joint_idx = nullptr;
  std::shared_ptr<Eigen::VectorXd> actions = nullptr;

  Eigen::Matrix3d ref_init_yaw_rot = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d body_init_yaw_rot = Eigen::Matrix3d::Identity();
  Eigen::Vector3d imu_install_bias = Eigen::Vector3d::Zero();

  int future_cmd_step = 0;
};

int GetObservationDim(const std::string& name, int num_actions);
Eigen::VectorXd GetObservation(const std::string& name, const ObsContext& ctx);

}  // namespace pm01_wse_obs
