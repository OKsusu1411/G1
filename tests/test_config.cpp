// The configuration file: equal to the export of the training, and mistakes in it are refused.
#include <algorithm>
#include <cmath>
#include <string>

#include "check.hpp"
#include "config.hpp"

namespace {

using g1::Config;

const std::string kFile = SOURCE_DIR "/config/g1_23dof.yaml";

// Loads the file with one text replaced.
Config with(const std::string& from, const std::string& to) {
  const std::string path = write_file("g1_test_config.yaml", replaced(read_file(kFile), from, to));
  struct Remove {
    const std::string& path;
    ~Remove() { std::filesystem::remove(path); }
  } remove{path};
  return g1::load_config(path);
}

}  // namespace

int main() {
  const Config config = g1::load_config(kFile);
  CHECK(config.control_frequency_hz == 100);
  CHECK(config.joint_stiffness[0] == 99.09842681884766F);  // machine type 10; type 4 would be 40.179
  CHECK(config.arm_joint_order.front() == 12);  // waist yaw comes first in the arm agent
  CHECK(config.leg_joint_order[0] == 0 && config.leg_joint_order[1] == 6);  // left, right alternate

  // ---- Every value is that of the training. The controller does not check this.
  const YAML::Node training = YAML::LoadFile(TRAINING_EXPORT);  // JSON is valid YAML
  const auto names = [](const std::vector<int>& joints) {
    std::vector<std::string> list;
    for (int joint : joints) list.push_back(g1::kJointNames[joint]);
    return list;
  };
  const auto list = [](const YAML::Node& node) { return node.as<std::vector<std::string>>(); };
  const auto range = [](const YAML::Node& node) { return node.as<std::vector<double>>(); };
  CHECK(1 / config.control_frequency_hz == training["timing"]["step_dt"].as<double>());
  CHECK(names(config.arm_joint_order) == list(training["joints"]["arm_names"]));
  CHECK(names(config.leg_joint_order) == list(training["joints"]["leg_names"]));

  const YAML::Node actuator = training["actuator"];  // arrays in the joint order of the training environment
  const auto order = list(training["joints"]["articulation_names"]);
  CHECK(order.size() == g1::kJointNames.size());
  for (const char* array : {"default_joint_pos", "stiffness", "damping", "pos_limits", "effort_limit"}) {
    CHECK(actuator[array].size() == order.size());
  }
  for (const char* joint : g1::kJointNames) CHECK(std::count(order.begin(), order.end(), joint) == 1);
  if (g_failures > 0) return test_result("test_config");  // the rows below would not exist
  for (int i = 0; i < g1::kJoints; ++i) {
    const std::string joint = g1::kJointNames[i];
    const auto k = static_cast<std::size_t>(std::find(order.begin(), order.end(), joint) - order.begin());
    const auto limits = range(actuator["pos_limits"][k]);
    const bool same = config.default_joint_pos[i] == actuator["default_joint_pos"][k].as<float>() &&
                      config.joint_stiffness[i] == actuator["stiffness"][k].as<float>() &&
                      config.joint_damping[i] == actuator["damping"][k].as<float>();
    if (!same) std::printf("%s differs from the training\n", joint.c_str());
    CHECK(same);
    CHECK(limits.size() == 2 && std::isfinite(limits[0]) && std::isfinite(limits[1]) &&
          config.default_joint_pos[i] >= limits[0] && config.default_joint_pos[i] <= limits[1]);
    // Machine type 10. The policies for type 4 have the weaker hip pitch gear with 88 N m.
    if (joint.find("hip_pitch") != std::string::npos) CHECK(actuator["effort_limit"][k].as<double>() == 139);
  }

  const YAML::Node policy = training["policy_cfg"];
  CHECK(config.history_length == policy["history_length"].as<int>());
  CHECK(policy["observation_space"]["arm"].as<int>() == 264 && policy["observation_space"]["leg"].as<int>() == 282);
  CHECK(config.action_scale == policy["action_scale_factor"]["arm"].as<double>());
  CHECK(config.action_scale == policy["action_scale_factor"]["leg"].as<double>());
  CHECK(config.gait_phase_period_s == 2 * policy["time_period"].as<double>());
  CHECK((std::vector<double>{config.vx_range[0], config.vx_range[1]}) == range(policy["command_ranges"]["lin_vel_x"]));
  CHECK((std::vector<double>{0, 0}) == range(policy["command_ranges"]["lin_vel_y"]));  // the controller always sends 0
  CHECK((std::vector<double>{config.wz_range[0], config.wz_range[1]}) == range(policy["command_ranges"]["ang_vel_z"]));

  // ---- Simulation is the default, and hardware mode is never chosen by accident
  CHECK(!config.hardware);
  for (const std::string wrong : {"", "HW", "hardware", "true", "[hw]"}) {
    CHECK_REFUSED(with("\nmode: sim ", "\nmode: " + wrong + " "), "mode");
  }
  CHECK_REFUSED(with("\nmode: sim ", "\nmode: hw "), "needs a network_interface");
  CHECK_REFUSED(with("\nnetwork_interface: \"\"", "\nnetwork_interface:"), "network_interface is missing");
  CHECK_REFUSED(with("\nmode: sim ", "\nmode: hw\nmode: sim "), "mode is given twice");
  CHECK_REFUSED(with("\nwz_range:", "\n---\nmode: hw\nwz_range:"), "must be one document");

  // ---- Mistakes in the file
  CHECK_REFUSED(g1::load_config("/nonexistent.yaml"), "cannot read");
  CHECK_REFUSED(with("vx_range: [0.0, 1.5]", "vx_range: [0.0, 1.5"), "cannot read");
  CHECK_REFUSED(with("control_frequency_hz: 100", "control_frequency_hz: 50"), "control_frequency_hz");
  for (const std::string key : {"mode", "control_frequency_hz", "default_joint_pos", "joint_stiffness", "joint_damping", "policy_path",
                          "network_interface", "arm_joint_order", "leg_joint_order", "history_length", "action_scale",
                          "gait_phase_period_s", "vx_range", "wz_range"}) {
    CHECK_REFUSED(with("\n" + key + ":", "\nx_" + key + ":"), key + " is missing");
  }
  CHECK_REFUSED(with("history_length: 5", "history_length: 5.5"), "history_length is missing or has the wrong type");
  CHECK_REFUSED(with("history_length: 5", "history_length: 0"), "history_length must be 1 to 100");
  CHECK_REFUSED(with("history_length: 5", "history_length: 2147483647"), "history_length must be 1 to 100");
  CHECK_REFUSED(with("action_scale: 0.5", "action_scale: half"), "action_scale is missing or has the wrong type");
  CHECK_REFUSED(with("action_scale: 0.5", "action_scale: .nan"), "action_scale must be > 0");
  CHECK_REFUSED(with("gait_phase_period_s: 1.0", "gait_phase_period_s: .inf"), "gait_phase_period_s must be > 0");
  CHECK_REFUSED(with("gait_phase_period_s: 1.0", "gait_phase_period_s: .nan"), "gait_phase_period_s must be > 0");
  CHECK_REFUSED(with("0.0, 0.2182, 0.0, 1.309, 0.0,", "0.0, 0.2182, 0.0, 1.309,"), "default_joint_pos must have 23");
  CHECK_REFUSED(with("0.0, 0.2182, 0.0, 1.309, 0.0,", "0.0, .nan, 0.0, 1.309, 0.0,"), "default_joint_pos is not finite");
  CHECK_REFUSED(with("99.09843, 99.09843, 40.179237,", "99.09843, -99.09843, 40.179237,"), "must be > 0");
  CHECK_REFUSED(with("6.3088017, 6.3088017, 2.5578897,", "6.3088017, 0.0, 2.5578897,"), "must be > 0");
  CHECK_REFUSED(with("wz_range: [-1.0, 1.0]", "wz_range: [1.0, -1.0]"), "does not contain 0");
  CHECK_REFUSED(with("vx_range: [0.0, 1.5]", "vx_range: [0.5, 1.5]"), "does not contain 0");
  CHECK_REFUSED(with("wz_range: [-1.0, 1.0]", "wz_range: [1.0]"), "wz_range must have 2");
  CHECK_REFUSED(with("  - waist_yaw_joint\n", ""), "must have 11 joints");
  CHECK_REFUSED(with("  - waist_yaw_joint", "  - left_elbow_joint"), "listed twice");
  CHECK_REFUSED(with("  - waist_yaw_joint", "  - waist_roll_joint"), "unknown joint");
  return test_result("test_config");
}
