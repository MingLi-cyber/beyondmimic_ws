#pragma once

#include <stdexcept>
#include <string>

#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

namespace robo
{

  // Resolve the best-matching YAML keyword for a joint name.
  // Single-pass: tracks the longest matching key directly, no intermediate vector.
  // Throws std::runtime_error if:
  //   - no key is a substring of joint_name
  //   - two keys of equal (maximum) length both match (ambiguous)
  inline std::string ResolveKeyword(const std::string &joint_name,
                                    const YAML::Node &node,
                                    const std::string &field_name)
  {
    std::string best;
    std::string ambiguous_key; // second key that ties with best
    std::size_t max_len = 0;

    for (const auto &entry : node)
    {
      const std::string key = entry.first.as<std::string>();
      if (joint_name.find(key) == std::string::npos)
        continue;

      if (key.size() > max_len)
      {
        max_len = key.size();
        best = key;
        ambiguous_key = ""; // longer match found, clear any previous tie
      }
      else if (key.size() == max_len)
      {
        ambiguous_key = key; // tie at current maximum
      }
    }

    if (best.empty())
    {
      const std::string msg = "[KeywordResolver] No keyword in " + field_name +
                              " matches joint '" + joint_name + "'";
      spdlog::error(msg);
      throw std::runtime_error(msg);
    }

    if (!ambiguous_key.empty())
    {
      const std::string msg = "[KeywordResolver] Ambiguous keywords in " + field_name +
                              " for joint '" + joint_name + "': '" +
                              best + "' vs '" + ambiguous_key + "'";
      spdlog::error(msg);
      throw std::runtime_error(msg);
    }

    return best;
  }

} // namespace robo
