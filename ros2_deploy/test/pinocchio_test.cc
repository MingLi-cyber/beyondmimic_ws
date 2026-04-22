#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/fwd.hpp"
#include "pinocchio/parsers/urdf.hpp"

#include "pinocchio/algorithm/center-of-mass.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/rnea.hpp"

#include <spdlog/spdlog.h>

namespace {

struct JointPairDebugItem {
  std::string label;
  std::string from_joint;
  std::string to_joint;
};

std::filesystem::path GetWorkspaceRoot() {
  const char* project_root = std::getenv("PROJECT_ROOT_DIR");
  if (project_root != nullptr && project_root[0] != '\0') {
    return std::filesystem::path(project_root);
  }
  return std::filesystem::path(ROBO_DEPLOY_WORKSPACE_ROOT);
}

pinocchio::JointIndex GetJointIndexOrThrow(const pinocchio::Model& model,
                                           std::string_view joint_name) {
  const pinocchio::JointIndex joint_id =
      model.getJointId(std::string(joint_name));
  if (joint_id >= model.njoints) {
    throw std::runtime_error("Joint not found in model: " +
                             std::string(joint_name));
  }
  return joint_id;
}

void PrintSection(const std::string& title) {
  std::cout << "\n== " << title << " ==" << std::endl;
}

void PrintModelSummary(const std::string& label, const pinocchio::Model& model) {
  PrintSection(label);
  std::cout << "name      : " << model.name << std::endl;
  std::cout << "nq / nv   : " << model.nq << " / " << model.nv << std::endl;
  std::cout << "njoints   : " << model.njoints << std::endl;
  std::cout << "nbodies   : " << model.nbodies << std::endl;
}

void PrintNeutralConfigurationSummary(const std::string& label,
                                      const Eigen::VectorXd& q) {
  PrintSection(label);
  bool has_non_zero = false;
  for (Eigen::Index i = 0; i < q.size(); ++i) {
    if (std::abs(q[i]) > 1e-12) {
      has_non_zero = true;
      std::cout << "q[" << i << "] = " << q[i] << std::endl;
    }
  }
  if (!has_non_zero) {
    std::cout << "all entries are zero" << std::endl;
  }
}

void PrintFloatingBaseSummary(const Eigen::VectorXd& q) {
  PrintSection("Floating Base State Breakdown");
  std::cout << "translation xyz : " << q.segment<3>(0).transpose()
            << std::endl;
  std::cout << "quaternion xyzw : " << q.segment<4>(3).transpose()
            << std::endl;
}

void PrintRelativePlacements(const pinocchio::Model& model,
                             const pinocchio::Data& data,
                             const std::vector<JointPairDebugItem>& items) {
  PrintSection("Key Relative Placements");
  for (const auto& item : items) {
    const pinocchio::JointIndex from_id =
        GetJointIndexOrThrow(model, item.from_joint);
    const pinocchio::JointIndex to_id =
        GetJointIndexOrThrow(model, item.to_joint);
    const Eigen::Vector3d delta =
        data.oMi[from_id].translation() - data.oMi[to_id].translation();
    std::cout << std::setw(28) << std::left << item.label << " : "
              << std::setw(14) << item.from_joint << " - "
              << std::setw(18) << item.to_joint << " = "
              << delta.transpose() << std::endl;
  }
}

void PrintJointPlacements(const std::string& label, const pinocchio::Model& model,
                          const pinocchio::Data& data) {
  PrintSection(label);
  std::cout << std::left << std::setw(6) << "index" << std::setw(28) << "joint"
            << "translation xyz" << std::endl;
  for (pinocchio::JointIndex joint_id = 0; joint_id < model.njoints;
       ++joint_id) {
    std::cout << std::left << std::setw(6) << joint_id << std::setw(28)
              << model.names[joint_id] << data.oMi[joint_id].translation().transpose()
              << std::endl;
  }
}

}  // namespace

int main() {
  const std::filesystem::path urdf_filename =
      GetWorkspaceRoot() /
      "src/simulation/assets/resource/robot/dex_l1/urdf/dex_l1.urdf";
  if (!std::filesystem::exists(urdf_filename)) {
    std::cerr << "URDF not found: " << urdf_filename << std::endl;
    return 1;
  }

  pinocchio::Model model, model_fixed;
  pinocchio::JointModelFreeFlyer base_joint;
  pinocchio::urdf::buildModel(urdf_filename.string(), base_joint, model);
  pinocchio::Data data = pinocchio::Data(model);
  pinocchio::urdf::buildModel(urdf_filename.string(), model_fixed);
  pinocchio::Data data_fixed = pinocchio::Data(model_fixed);

  Eigen::VectorXd q = pinocchio::neutral(model);
  Eigen::VectorXd q_fixed = pinocchio::neutral(model_fixed);
  const std::vector<JointPairDebugItem> key_joint_pairs = {
      {"root_to_head_yaw", "root_joint", "HEAD_YAW_J1"},
      {"root_to_left_elbow", "root_joint", "ELBOW_YAW_L_J4"},
      {"left_shoulder_to_wrist", "SHOULDER_PITCH_L_J1", "WRIST_ROLL_L_J7"},
      {"left_hip_to_ankle", "HIP_PITCH_L_J1", "ANKLE_ROLL_L_J6"},
      {"right_hip_to_ankle", "HIP_PITCH_R_J1", "ANKLE_ROLL_R_J6"},
  };

  auto start = std::chrono::high_resolution_clock::now();
  pinocchio::crba(model, data, q);
  pinocchio::crba(model_fixed, data_fixed, q_fixed);
  pinocchio::forwardKinematics(model, data, q);
  pinocchio::forwardKinematics(model_fixed, data_fixed, q_fixed);
  pinocchio::centerOfMass(model, data, q);
  pinocchio::centerOfMass(model_fixed, data_fixed, q_fixed);
  data.M.triangularView<Eigen::Lower>() =
      data.M.transpose().triangularView<Eigen::Lower>();
  data_fixed.M.triangularView<Eigen::Lower>() =
      data_fixed.M.transpose().triangularView<Eigen::Lower>();
  const auto end = std::chrono::high_resolution_clock::now();
  const std::chrono::duration<double, std::milli> duration = end - start;

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "URDF: " << urdf_filename << std::endl;
  std::cout << "Evaluation time: " << duration.count() << " ms" << std::endl;

  PrintModelSummary("Floating Base Model", model);
  PrintFloatingBaseSummary(q);
  PrintNeutralConfigurationSummary("Floating Base Non-zero Neutral Entries", q);
  PrintModelSummary("Fixed Base Model", model_fixed);
  PrintNeutralConfigurationSummary("Fixed Base Non-zero Neutral Entries",
                                   q_fixed);

  PrintSection("Dynamics Summary");
  std::cout << "floating total mass : " << data.mass[0] << std::endl;
  std::cout << "fixed total mass    : " << data_fixed.mass[0] << std::endl;
  std::cout << "floating COM        : " << data.com[0].transpose()
            << std::endl;
  std::cout << "fixed COM           : " << data_fixed.com[0].transpose()
            << std::endl;
  std::cout << "floating M size     : " << data.M.rows() << " x "
            << data.M.cols() << std::endl;
  std::cout << "fixed M size        : " << data_fixed.M.rows() << " x "
            << data_fixed.M.cols() << std::endl;

  PrintRelativePlacements(model, data, key_joint_pairs);
  PrintJointPlacements("Floating Base Joint Placements", model, data);
  PrintJointPlacements("Fixed Base Joint Placements", model_fixed, data_fixed);

  spdlog::info("Loaded URDF from {}", urdf_filename.string());
  spdlog::info("Floating base total mass: {}", data.mass[0]);
  spdlog::info("Fixed base total mass: {}", data_fixed.mass[0]);

  return 0;
}
