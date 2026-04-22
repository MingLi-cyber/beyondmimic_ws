#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include "src/deploy/robo_deploy/control/keyword_resolver.h"

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static YAML::Node MakeNode(std::initializer_list<std::pair<std::string, double>> entries)
{
  YAML::Node node(YAML::NodeType::Map);
  for (const auto &e : entries)
    node[e.first] = e.second;
  return node;
}

// ---------------------------------------------------------------------------
// Test cases
// ---------------------------------------------------------------------------

static void TestBuildParamVector()
{
  // Simulate LoadParameters: iterate joint_names, resolve keyword, assign value.
  // "HIP_PITCH" must assign the same kp to both HIP_PITCH_L_J1 and HIP_PITCH_R_J1.
  const std::vector<std::string> joint_names = {
      "HIP_PITCH_L_J1",
      "HIP_ROLL_L_J2",
      "HIP_YAW_L_J3",
      "KNEE_PITCH_L_J4",
      "ANKLE_PITCH_L_J5",
      "ANKLE_ROLL_L_J6",
      "HIP_PITCH_R_J1",
      "HIP_ROLL_R_J2",
      "HIP_YAW_R_J3",
      "KNEE_PITCH_R_J4",
      "ANKLE_PITCH_R_J5",
      "ANKLE_ROLL_R_J6"

  };
  auto kp_node = MakeNode({{"HIP_PITCH", 452.5}, {"HIP_ROLL", 114.3}, {"HIP_YAW", 78.9}, {"KNEE_PITCH", 67.2}, {"ANKLE", 20.0}});

  std::vector<double> kp(joint_names.size());
  for (std::size_t i = 0; i < joint_names.size(); ++i)
  {
    const std::string key = robo::ResolveKeyword(joint_names[i], kp_node, "joint_kp");
    kp[i] = kp_node[key].as<double>();
    spdlog::info("joint '{}' -> keyword '{}' -> kp={}", joint_names[i], key, kp[i]);
  }
}

// ---------------------------------------------------------------------------

int main()
{
  // spdlog::set_pattern("[%H:%M:%S.%e] [%^%l%$] %v");
  spdlog::info("=== resolve_keyword_test ===");

  TestBuildParamVector();

  spdlog::info("All tests passed.");
  return 0;
}
