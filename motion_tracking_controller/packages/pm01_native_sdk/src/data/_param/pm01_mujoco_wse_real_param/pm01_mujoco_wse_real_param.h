#pragma once

#include <iostream>
#include <string>

#include "basic_param/basic_param.h"
#include "parameter/parameter_loader.h"

namespace data {

class Pm01MujocoWseRealParam : public BasicParam {
 public:
  Pm01MujocoWseRealParam(std::string_view tag = "pm01_mujoco_wse_real") : BasicParam(tag) {
    num_actions = joint_names.size();
  }

  DEFINE_PARAM_SCOPE(scope_);

  std::string LOAD_PARAM(policy_file);
  std::string LOAD_PARAM(trajectory_file_npz);

  std::vector<std::string> LOAD_PARAM(joint_names);
  Eigen::VectorXd LOAD_PARAM(joint_stiffness);
  Eigen::VectorXd LOAD_PARAM(joint_damping);
  Eigen::VectorXd LOAD_PARAM(default_joint_pos);

  std::vector<std::string> LOAD_PARAM(observation_names);
  std::vector<int> LOAD_PARAM(observation_history_lengths);
  Eigen::VectorXd LOAD_PARAM(action_scale);
  bool LOAD_PARAM(resident_control);

  double LOAD_PARAM(alignment_duration);
  double LOAD_PARAM(alignment_bias_threshold);
  double LOAD_PARAM(startup_reference_hold_duration);

  int num_actions;
};

}  // namespace data
