#pragma once

#include <optional>
#include <string>
#include <vector>

#include "basic_param/basic_param.h"
#include "parameter/parameter_loader.h"

namespace data {

class ReadyParam : public BasicParam {
 public:
  ReadyParam(std::string_view tag = "ready") : BasicParam(tag) { num_actions = joint_names.size(); }

  DEFINE_PARAM_SCOPE(scope_);

  std::string LOAD_PARAM(trajectory_file_npz);
  std::vector<std::string> LOAD_PARAM(joint_names);
  Eigen::VectorXd LOAD_PARAM(joint_stiffness);
  Eigen::VectorXd LOAD_PARAM(joint_damping);

  double LOAD_PARAM(duration);
  std::optional<double> LOAD_PARAM(initial_joint_position_bias_threshold);

  int num_actions;
};

}  // namespace data
