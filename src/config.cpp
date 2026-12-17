#include "config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace g1 {
namespace {

// Joint names in the order of kJointSlots.
constexpr std::array<const char*, kJoints> kJointNames = {
    "left_hip_pitch_joint",  "left_hip_roll_joint",  "left_hip_yaw_joint",
    "left_knee_joint",       "left_ankle_pitch_joint",  "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint",      "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint",
    "left_shoulder_pitch_joint",  "left_shoulder_roll_joint",  "left_shoulder_yaw_joint",
    "left_elbow_joint",           "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint",          "right_wrist_roll_joint",
};

[[noreturn]] void fail(const std::string& what) { throw std::runtime_error("config: " + what); }

void expect(bool ok, const std::string& what) {
  if (!ok) fail(what);
}

// Checks that `node` is a map with exactly the given keys, and returns it.
YAML::Node checked_map(const YAML::Node& node, const std::string& name, const std::set<std::string>& keys) {
  expect(node && node.IsMap(), "missing section " + name);
  std::set<std::string> seen;
  for (const auto& entry : node) {
    const auto key = entry.first.as<std::string>();
    expect(keys.count(key) == 1, "unknown key " + name + "." + key);
    expect(seen.insert(key).second, "duplicate key " + name + "." + key);
  }
  for (const auto& key : keys) expect(seen.count(key) == 1, "missing key " + name + "." + key);
  return node;
}

double number(const YAML::Node& node, const std::string& name) {
  double value = 0;
  try {
    value = node.as<double>();
  } catch (const YAML::Exception&) {
    fail(name + " is not a number");
  }
  expect(std::isfinite(value), name + " is not finite");
  return value;
}

double positive(const YAML::Node& node, const std::string& name) {
  const double value = number(node, name);
  expect(value > 0, name + " must be > 0");
  return value;
}

// Safety values. They are written in the file to be seen there, but a file with other values is refused: a change
// needs its own evidence and review, and then also a change here.
double reviewed(const YAML::Node& node, const std::string& name, double value) {
  expect(number(node, name) == value, name + " must be " + std::to_string(value) + " (reviewed safety value)");
  return value;
}

int integer(const YAML::Node& node, const std::string& name) {
  try {
    return node.as<int>();
  } catch (const YAML::Exception&) {
    fail(name + " is not an integer");
  }
}

std::string text(const YAML::Node& node, const std::string& name) {
  expect(node.IsScalar() && !node.Scalar().empty(), name + " is not a string");
  return node.Scalar();
}

std::array<double, 2> range(const YAML::Node& node, const std::string& name) {
  expect(node.IsSequence() && node.size() == 2, name + " must have 2 entries");
  const std::array<double, 2> value = {number(node[0], name), number(node[1], name)};
  expect(value[0] <= value[1], name + " is reversed");
  return value;
}

void read_joints(const YAML::Node& list, Config& config) {
  expect(list.IsSequence() && list.size() == kJoints, "joints must have 23 entries");
  for (int i = 0; i < kJoints; ++i) {
    const std::string name = kJointNames[i];
    const auto node = checked_map(list[i], "joints[" + std::to_string(i) + "]",
                                  {"name", "slot", "q_default", "kp", "kd", "effort_limit", "velocity_limit",
                                   "position_limit"});
    JointConfig& joint = config.joints[i];
    joint.name = text(node["name"], "joint name");
    expect(joint.name == name, "joint " + std::to_string(i) + " must be " + name + ", found " + joint.name);
    expect(integer(node["slot"], name + ".slot") == kJointSlots[i],
           name + ".slot must be " + std::to_string(kJointSlots[i]));
    joint.q_default = number(node["q_default"], name + ".q_default");
    joint.kp = positive(node["kp"], name + ".kp");
    joint.kd = positive(node["kd"], name + ".kd");
    joint.effort_limit = positive(node["effort_limit"], name + ".effort_limit");
    joint.velocity_limit = positive(node["velocity_limit"], name + ".velocity_limit");
    joint.position_limit = range(node["position_limit"], name + ".position_limit");
    expect(joint.q_default >= joint.position_limit[0] && joint.q_default <= joint.position_limit[1],
           name + ".q_default is outside position_limit");
  }
}

// Joint names -> indices into config.joints. `used` catches a joint that is listed twice.
std::vector<int> joint_indices(const YAML::Node& list, const std::string& name, std::set<int>& used) {
  expect(list.IsSequence(), name + " must be a list");
  std::vector<int> indices;
  for (const auto& node : list) {
    const std::string joint = text(node, name);
    const auto found = std::find(kJointNames.begin(), kJointNames.end(), joint);
    expect(found != kJointNames.end(), name + ": unknown joint " + joint);
    const int index = static_cast<int>(found - kJointNames.begin());
    expect(used.insert(index).second, name + ": joint listed twice: " + joint);
    indices.push_back(index);
  }
  return indices;
}

void read_policy(const YAML::Node& section, PolicyConfig& policy) {
  const auto node = checked_map(section, "policy",
                                {"onnx", "sha256", "training_spec", "input", "output", "observation_size",
                                 "joint_order", "history", "action_scale", "phase_period_s", "command_range"});
  policy.onnx = text(node["onnx"], "policy.onnx");
  policy.sha256 = text(node["sha256"], "policy.sha256");
  expect(policy.sha256.size() == 64 && policy.sha256.find_first_not_of("0123456789abcdef") == std::string::npos,
         "policy.sha256 is not a lowercase sha256");
  policy.training_spec = text(node["training_spec"], "policy.training_spec");
  policy.input = text(node["input"], "policy.input");
  policy.output = text(node["output"], "policy.output");

  const auto size = checked_map(node["observation_size"], "policy.observation_size", {"arm", "leg"});
  policy.obs_arm = integer(size["arm"], "policy.observation_size.arm");
  policy.obs_leg = integer(size["leg"], "policy.observation_size.leg");
  const auto order = checked_map(node["joint_order"], "policy.joint_order", {"arm", "leg"});
  std::set<int> used;
  policy.arm_joints = joint_indices(order["arm"], "policy.joint_order.arm", used);
  policy.leg_joints = joint_indices(order["leg"], "policy.joint_order.leg", used);
  expect(used.size() == kJoints, "policy.joint_order must list all 23 joints");

  policy.history = integer(node["history"], "policy.history");
  expect(policy.history > 0, "policy.history must be > 0");
  // One frame: gyro 3, gravity 3, command 3, sin and cos of the phase, then q, dq and previous action of each joint.
  const auto expected_size = [&](const std::vector<int>& joints) {
    return (1 + policy.history) * (11 + 3 * static_cast<int>(joints.size()));
  };
  expect(policy.obs_arm == expected_size(policy.arm_joints) && policy.obs_leg == expected_size(policy.leg_joints),
         "policy.observation_size does not match joint_order and history");
  policy.action_scale = positive(node["action_scale"], "policy.action_scale");
  policy.phase_period_s = positive(node["phase_period_s"], "policy.phase_period_s");
  const auto command = checked_map(node["command_range"], "policy.command_range", {"vx", "vy", "wz"});
  policy.vx = range(command["vx"], "policy.command_range.vx");
  policy.vy = range(command["vy"], "policy.command_range.vy");
  policy.wz = range(command["wz"], "policy.command_range.wz");
}

// A relative path starts at the folder of the configuration file, not at the working directory.
std::string resolved(const std::string& config_path, const std::string& file) {
  const std::filesystem::path path(file);
  return path.is_absolute() ? file : (std::filesystem::path(config_path).parent_path() / path).string();
}

}  // namespace

Config Config::parse(const std::string& yaml_text) {
  YAML::Node file;
  try {
    file = YAML::Load(yaml_text);
  } catch (const YAML::Exception& error) {
    fail(std::string("YAML syntax: ") + error.what());
  }
  const auto root = checked_map(file, "file", {"robot", "control", "joints", "policy", "fsm"});
  Config config;

  const auto robot = checked_map(root["robot"], "robot", {"name", "mode_machine", "mode_pr", "hardware_domain"});
  expect(text(robot["name"], "robot.name") == "g1_23dof", "robot.name must be g1_23dof");
  config.mode_machine = integer(robot["mode_machine"], "robot.mode_machine");
  config.mode_pr = integer(robot["mode_pr"], "robot.mode_pr");
  config.hardware_domain = integer(robot["hardware_domain"], "robot.hardware_domain");
  expect(config.mode_machine == 10, "robot.mode_machine must be 10 (G1 23-DoF, g1_23dof_mode_10)");
  expect(config.mode_pr == 0, "robot.mode_pr must be 0 (ankles as pitch and roll)");
  expect(config.hardware_domain == 0, "robot.hardware_domain must be 0");

  const auto control = checked_map(root["control"], "control",
                                   {"frequency_hz", "state_timeout_s", "command_timeout_s", "first_command_timeout_s"});
  const double frequency = positive(control["frequency_hz"], "control.frequency_hz");
  expect(frequency == 100, "control.frequency_hz must be 100 (the policy was trained at 100 Hz)");
  config.control.period_s = 1 / frequency;
  config.control.state_timeout_s = reviewed(control["state_timeout_s"], "control.state_timeout_s", 0.02);
  config.control.command_timeout_s = reviewed(control["command_timeout_s"], "control.command_timeout_s", 0.03);
  config.control.first_command_timeout_s =
      reviewed(control["first_command_timeout_s"], "control.first_command_timeout_s", 0.02);

  read_joints(root["joints"], config);
  // Machine type 10 is the robot with the stronger hip-pitch gear. This catches the parameters of type 4 (88 N m).
  expect(config.joints[0].effort_limit == 139 && config.joints[6].effort_limit == 139,
         "hip pitch effort_limit must be 139 for mode_machine 10");
  read_policy(root["policy"], config.policy);

  const auto fsm = checked_map(root["fsm"], "fsm",
                               {"passive_kd", "fixstand_duration_s", "max_tilt_rad", "exit_damping_s"});
  config.fsm.passive_kd = reviewed(fsm["passive_kd"], "fsm.passive_kd", 3);
  config.fsm.fixstand_duration_s = reviewed(fsm["fixstand_duration_s"], "fsm.fixstand_duration_s", 3);
  config.fsm.max_tilt_rad = reviewed(fsm["max_tilt_rad"], "fsm.max_tilt_rad", 1);
  config.fsm.exit_damping_s = reviewed(fsm["exit_damping_s"], "fsm.exit_damping_s", 2);
  return config;
}

Config Config::load(const std::string& path) {
  std::ifstream file(path);
  expect(static_cast<bool>(file), "cannot open " + path);
  std::stringstream content;
  content << file.rdbuf();
  Config config = parse(content.str());
  config.policy.onnx = resolved(path, config.policy.onnx);
  config.policy.training_spec = resolved(path, config.policy.training_spec);
  return config;
}

std::vector<std::string> differences_from_training(const Config& config) {
  const PolicyConfig& policy = config.policy;
  std::vector<std::string> found;
  const auto compare = [&](const std::string& name, const auto& ours, const auto& training) {
    if (!(ours == training)) found.push_back(name);
  };
  try {
    const YAML::Node spec = YAML::LoadFile(policy.training_spec);  // JSON is valid YAML
    compare("policy file (sha256)", policy.sha256, spec["onnx"]["sha256"].as<std::string>());
    compare("input tensor name", policy.input, spec["onnx"]["inputs"][0]["name"].as<std::string>());
    compare("output tensor name", policy.output, spec["onnx"]["outputs"][0]["name"].as<std::string>());
    compare("control period", config.control.period_s, spec["timing"]["step_dt"].as<double>());

    const auto names = [&](const std::vector<int>& joints) {
      std::vector<std::string> list;
      for (int i : joints) list.push_back(config.joints[i].name);
      return list;
    };
    const auto list = [](const YAML::Node& node) { return node.as<std::vector<std::string>>(); };
    compare("policy joint order, arm", names(policy.arm_joints), list(spec["joints"]["arm_names"]));
    compare("policy joint order, leg", names(policy.leg_joints), list(spec["joints"]["leg_names"]));

    const auto pair = [](const YAML::Node& node) {
      return std::array<double, 2>{node[0].as<double>(), node[1].as<double>()};
    };
    const auto articulation = list(spec["joints"]["articulation_names"]);
    const YAML::Node actuator = spec["actuator"];
    for (const JointConfig& joint : config.joints) {
      const auto at = std::find(articulation.begin(), articulation.end(), joint.name);
      if (at == articulation.end()) {
        found.push_back(joint.name + " is not in the training");
        continue;
      }
      const auto k = static_cast<std::size_t>(at - articulation.begin());
      compare(joint.name + " q_default", joint.q_default, actuator["default_joint_pos"][k].as<double>());
      compare(joint.name + " kp", joint.kp, actuator["stiffness"][k].as<double>());
      compare(joint.name + " kd", joint.kd, actuator["damping"][k].as<double>());
      compare(joint.name + " effort_limit", joint.effort_limit, actuator["effort_limit"][k].as<double>());
      compare(joint.name + " velocity_limit", joint.velocity_limit, actuator["velocity_limit"][k].as<double>());
      compare(joint.name + " position_limit", joint.position_limit, pair(actuator["pos_limits"][k]));
    }

    const YAML::Node trained = spec["policy_cfg"];
    compare("observation size, arm", policy.obs_arm, trained["observation_space"]["arm"].as<int>());
    compare("observation size, leg", policy.obs_leg, trained["observation_space"]["leg"].as<int>());
    compare("history", policy.history, trained["history_length"].as<int>());
    compare("action scale, arm", policy.action_scale, trained["action_scale_factor"]["arm"].as<double>());
    compare("action scale, leg", policy.action_scale, trained["action_scale_factor"]["leg"].as<double>());
    compare("phase period", policy.phase_period_s, 2 * trained["time_period"].as<double>());
    compare("command range vx", policy.vx, pair(trained["command_ranges"]["lin_vel_x"]));
    compare("command range vy", policy.vy, pair(trained["command_ranges"]["lin_vel_y"]));
    compare("command range wz", policy.wz, pair(trained["command_ranges"]["ang_vel_z"]));
  } catch (const YAML::Exception& error) {
    found.push_back("training_spec " + policy.training_spec + " cannot be used: " + error.what());
  }
  return found;
}

}  // namespace g1
