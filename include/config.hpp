// Robot and policy configuration: config/g1_23dof.yaml, read once at start and checked completely.
#pragma once

#include <array>
#include <string>
#include <vector>

#include "types.hpp"

namespace g1 {

struct JointConfig {
  std::string name;
  double q_default = 0;       // default pose [rad]; the policy's actions are offsets from it
  double kp = 0, kd = 0;      // gains of the training, sent to the motors in FixStand and RL
  double effort_limit = 0;    // [N m]   training value, for information: nothing here limits torque
  double velocity_limit = 0;  // [rad/s] training value, for information
  std::array<double, 2> position_limit{};  // [rad] for information: targets are not clamped (decision O12)
};

struct ControlConfig {
  double period_s = 0;                 // 1 / frequency_hz; one policy step per control cycle
  double state_timeout_s = 0;          // LowState older than this, or a gap longer than this: fault
  double command_timeout_s = 0;        // an RL command is not sent if the state behind it is older than this
  double first_command_timeout_s = 0;  // the first RL command must be sent this soon after RL entry
};

struct PolicyConfig {
  std::string onnx, sha256, training_spec;  // file paths are relative to the configuration file
  std::string input, output;                // tensor names
  int obs_arm = 0, obs_leg = 0;             // observation entries per agent
  std::vector<int> arm_joints, leg_joints;  // policy order as indices into Config::joints (named in the file)
  int history = 0;                          // earlier frames per agent, besides the current one
  double action_scale = 0, phase_period_s = 0;
  std::array<double, 2> vx{}, vy{}, wz{};   // command ranges of the training
  int obs_size() const { return obs_arm + obs_leg; }
};

struct FsmConfig {
  double passive_kd = 0, fixstand_duration_s = 0, max_tilt_rad = 0, exit_damping_s = 0;
};

struct Config {
  int mode_machine = 0, mode_pr = 0, hardware_domain = 0;
  ControlConfig control;
  std::array<JointConfig, kJoints> joints;  // same order as kJointSlots
  PolicyConfig policy;
  FsmConfig fsm;

  // Both throw std::runtime_error that names the field for anything missing, unknown or inconsistent.
  static Config load(const std::string& path);
  static Config parse(const std::string& yaml_text);
};

// Compares the configuration with the export of the training environment that belongs to the policy
// (policy.training_spec): policy file hash, gains, default pose, limits, joint order, scales, rates. One text per
// difference; empty = policy and robot parameters belong together. Hardware mode starts only if it is empty.
std::vector<std::string> differences_from_training(const Config& config);

}  // namespace g1
