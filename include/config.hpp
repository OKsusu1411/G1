// Configuration of robot and policy: config/g1_23dof.yaml, read once at start. Field names = keys of the file.
// Only mistakes that would make the robot move wrongly are refused here. That the values are those of the training is
// checked offline by test_config.
#ifndef G1_CONFIG_HPP
#define G1_CONFIG_HPP

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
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

// One required setting. yaml-cpp finds missing keys, wrong types and wrong array sizes; this adds the name of the key.
template <class T>
T load_setting(const YAML::Node& file, const std::string& key) {
  try {
    return file[key].as<T>();
  } catch (const YAML::Exception& error) {
    throw std::runtime_error("config: " + key + ": " + error.what());
  }
}

// Joint names -> joint indices.
inline std::vector<int> load_joint_order(const YAML::Node& file, const std::string& key) {
  std::vector<int> order;
  for (const auto& name : load_setting<std::vector<std::string>>(file, key)) {
    const auto joint = std::find(kJointNames.begin(), kJointNames.end(), name);
    if (joint == kJointNames.end()) throw std::runtime_error("config: " + key + ": unknown joint " + name);
    order.push_back(static_cast<int>(joint - kJointNames.begin()));
  }
  return order;
}

inline Config load_config(const std::string& path) {
  const YAML::Node file = YAML::LoadFile(path);
  Config config;

  // Hardware mode only by its exact name: a missing or misspelled mode never reaches the robot.
  const auto mode = load_setting<std::string>(file, "mode");
  if (mode != "sim" && mode != "hw") throw std::runtime_error("config: mode must be sim or hw");
  config.hardware = mode == "hw";
  config.network_interface = load_setting<std::string>(file, "network_interface");
  if (config.hardware && config.network_interface.empty()) {
    throw std::runtime_error("config: mode hw needs a network_interface");  // DDS would choose one by itself
  }

  config.control_frequency_hz = load_setting<double>(file, "control_frequency_hz");
  if (config.control_frequency_hz != 100) throw std::runtime_error("config: the policy was trained at 100 Hz");

  config.default_joint_pos = load_setting<JointArray>(file, "default_joint_pos");
  config.joint_stiffness = load_setting<JointArray>(file, "joint_stiffness");
  config.joint_damping = load_setting<JointArray>(file, "joint_damping");
  for (int i = 0; i < kJoints; ++i) {  // these go to the motors as they are; a negative gain drives a joint away
    const float q = config.default_joint_pos[i], kp = config.joint_stiffness[i], kd = config.joint_damping[i];
    if (!std::isfinite(q) || !std::isfinite(kp) || !std::isfinite(kd) || kp <= 0 || kd <= 0) {
      throw std::runtime_error(std::string("config: pose or gain of ") + kJointNames[i]);
    }
  }

  const std::filesystem::path policy = load_setting<std::string>(file, "policy_path");
  config.policy_path = (std::filesystem::path(path).parent_path() / policy).string();
  config.arm_joint_order = load_joint_order(file, "arm_joint_order");
  config.leg_joint_order = load_joint_order(file, "leg_joint_order");
  // Every joint exactly once: otherwise one joint gets the action of another, or none at all.
  std::vector<int> joints = config.arm_joint_order;
  joints.insert(joints.end(), config.leg_joint_order.begin(), config.leg_joint_order.end());
  std::sort(joints.begin(), joints.end());
  const bool each_once = std::adjacent_find(joints.begin(), joints.end()) == joints.end();
  if (config.arm_joint_order.size() != 11 || config.leg_joint_order.size() != 12 || !each_once) {
    throw std::runtime_error("config: arm_joint_order (11) and leg_joint_order (12) must name every joint once");
  }

  config.history_length = load_setting<int>(file, "history_length");
  config.action_scale = load_setting<double>(file, "action_scale");
  config.gait_phase_period_s = load_setting<double>(file, "gait_phase_period_s");
  config.vx_range = load_setting<std::array<double, 2>>(file, "vx_range");
  config.wz_range = load_setting<std::array<double, 2>>(file, "wz_range");
  return config;
}

}  // namespace g1

#endif  // G1_CONFIG_HPP
