// Configuration of robot and policy: config/g1_23dof.yaml, read once at start. Field names = keys of the file.
#ifndef G1_CONFIG_HPP
#define G1_CONFIG_HPP

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "types.hpp"

namespace g1 {

struct Config {
  bool hardware = false;          // mode: sim or hw
  std::string network_interface;  // hardware only; simulation always uses lo

  double control_frequency_hz = 0;

  JointArray default_joint_pos{};  // [rad]       the policy's actions are offsets from it
  JointArray joint_stiffness{};    // [N m/rad]   kp, sent to the motors in FixStand and RL
  JointArray joint_damping{};      // [N m s/rad] kd

  std::string policy_path;                            // a relative path in the file starts at the folder of the file
  std::vector<int> arm_joint_order, leg_joint_order;  // joint index of each policy entry; names in the file
  int history_length = 0;                             // earlier frames per agent, besides the current one
  double action_scale = 0, gait_phase_period_s = 0;
  std::array<double, 2> vx_range{}, wz_range{};  // velocity command, forward [m/s] and turn rate [rad/s]
};

inline void require(bool ok, const std::string& what) {
  if (!ok) throw std::runtime_error("config: " + what);
}

template <class T>
T load_setting(const YAML::Node& file, const std::string& key) {
  try {
    if (file[key].IsNull()) throw YAML::Exception(file[key].Mark(), "no value");  // would be the string "null"
    return file[key].as<T>();
  } catch (const YAML::Exception&) {
    throw std::runtime_error("config: " + key + " is missing or has the wrong type");
  }
}

// `size` finite numbers.
template <class T, std::size_t size>
void load_array(std::array<T, size>& values, const YAML::Node& file, const std::string& key) {
  const auto list = load_setting<std::vector<T>>(file, key);
  require(list.size() == size, key + " must have " + std::to_string(size) + " entries");
  require(std::all_of(list.begin(), list.end(), [](T v) { return std::isfinite(v); }), key + " is not finite");
  std::copy(list.begin(), list.end(), values.begin());
}

// Throws std::runtime_error that names the key. That the values belong to the policy is checked by the tests.
inline Config load_config(const std::string& path) {
  YAML::Node file;
  try {
    const auto documents = YAML::LoadAllFromFile(path);
    require(documents.size() == 1, path + " must be one document");  // others would silently be ignored
    file = documents[0];
  } catch (const YAML::Exception& error) {
    throw std::runtime_error("config: cannot read " + path + ": " + error.what());
  }
  require(file.IsMap(), path + " is not a list of settings");
  std::set<std::string> keys;
  for (const auto& setting : file) {
    const auto key = setting.first.as<std::string>();
    require(keys.insert(key).second, key + " is given twice");  // otherwise the first one would silently win
  }

  Config config;
  const auto mode = load_setting<std::string>(file, "mode");
  require(mode == "sim" || mode == "hw", "mode must be sim or hw");
  config.hardware = mode == "hw";
  config.network_interface = load_setting<std::string>(file, "network_interface");
  require(!config.hardware || !config.network_interface.empty(), "mode hw needs a network_interface");

  config.control_frequency_hz = load_setting<double>(file, "control_frequency_hz");
  require(config.control_frequency_hz == 100, "control_frequency_hz must be 100, the rate of the policy");

  load_array(config.default_joint_pos, file, "default_joint_pos");
  load_array(config.joint_stiffness, file, "joint_stiffness");
  load_array(config.joint_damping, file, "joint_damping");
  for (int i = 0; i < kJoints; ++i) {
    require(config.joint_stiffness[i] > 0 && config.joint_damping[i] > 0, "joint_stiffness and joint_damping must be > 0");
  }

  const std::filesystem::path policy = load_setting<std::string>(file, "policy_path");
  config.policy_path = (std::filesystem::path(path).parent_path() / policy).string();

  std::array<bool, kJoints> used{};
  const auto load_order = [&](const std::string& key, std::size_t size) {
    std::vector<int> order;
    for (const auto& name : load_setting<std::vector<std::string>>(file, key)) {
      const auto joint = std::find(kJointNames.begin(), kJointNames.end(), name) - kJointNames.begin();
      require(joint < kJoints, key + ": unknown joint " + name);
      require(!used[joint], key + ": joint listed twice: " + name);
      used[joint] = true;
      order.push_back(static_cast<int>(joint));
    }
    require(order.size() == size, key + " must have " + std::to_string(size) + " joints");
    return order;
  };
  config.arm_joint_order = load_order("arm_joint_order", 11);
  config.leg_joint_order = load_order("leg_joint_order", 12);

  config.history_length = load_setting<int>(file, "history_length");
  require(config.history_length > 0 && config.history_length <= 100, "history_length must be 1 to 100");
  config.action_scale = load_setting<double>(file, "action_scale");
  require(std::isfinite(config.action_scale) && config.action_scale > 0, "action_scale must be > 0");
  config.gait_phase_period_s = load_setting<double>(file, "gait_phase_period_s");
  require(config.gait_phase_period_s > 0 && config.gait_phase_period_s <= 100, "gait_phase_period_s must be > 0 and <= 100");
  load_array(config.vx_range, file, "vx_range");
  load_array(config.wz_range, file, "wz_range");
  for (const auto& range : {config.vx_range, config.wz_range}) {
    require(range[0] <= 0 && range[1] >= 0, "a velocity range does not contain 0");
  }
  return config;
}

}  // namespace g1

#endif  // G1_CONFIG_HPP
