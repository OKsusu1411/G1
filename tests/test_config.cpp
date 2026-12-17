// The configuration file: correct as it is, mistakes refused, and equal to the export of the training.
#include <algorithm>
#include <string>

#include "check.hpp"
#include "config.hpp"
#include "policy.hpp"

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

// The export of the training with one text replaced.
YAML::Node export_with(const std::string& from, const std::string& to) {
  return YAML::Load(replaced(read_file(SOURCE_DIR "/config/training/agent_92000_mode10.json"), from, to));
}

bool reported(const Config& config, const YAML::Node& training, const std::string& what) {
  const auto found = g1::differences_from_training(config, training);
  return std::any_of(found.begin(), found.end(), [&](const auto& text) { return text.find(what) != std::string::npos; });
}

}  // namespace

int main() {
  const Config config = g1::load_config(kFile);
  CHECK(config.control_frequency_hz == 100);
  CHECK(config.joint_stiffness[0] == 99.09842681884766F);  // machine type 10; type 4 would be 40.179
  CHECK(config.arm_joint_order.front() == 12);  // waist yaw comes first in the arm agent
  CHECK(config.leg_joint_order[0] == 0 && config.leg_joint_order[1] == 6);  // left, right alternate

  // Every value equals the export of the training.
  const YAML::Node training = g1::load_yaml(config.training_export_path);
  for (const auto& difference : g1::differences_from_training(config, training)) {
    std::printf("difference: %s\n", difference.c_str());
    CHECK(false);
  }

  // Mistakes in the file.
  CHECK_REFUSED(g1::load_config("/nonexistent.yaml"), "cannot read");
  CHECK_REFUSED(with("vy_range: [0.0, 0.0]", "vy_range: [0.0, 0.0"), "cannot read");
  CHECK_REFUSED(with("control_frequency_hz: 100", "control_frequency_hz: 50"), "control_frequency_hz");
  for (const std::string key : {"control_frequency_hz", "default_joint_pos", "joint_stiffness", "joint_damping", "policy_path",
                          "training_export_path", "arm_joint_order", "leg_joint_order", "history_length", "action_scale",
                          "gait_phase_period_s", "vx_range", "vy_range", "wz_range"}) {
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
  CHECK_REFUSED(with("wz_range: [-1.0, 1.0]", "wz_range: [1.0, -1.0]"), "reversed");
  CHECK_REFUSED(with("wz_range: [-1.0, 1.0]", "wz_range: [1.0]"), "wz_range must have 2");
  CHECK_REFUSED(with("  - waist_yaw_joint\n", ""), "must have 11 joints");
  CHECK_REFUSED(with("  - waist_yaw_joint", "  - left_elbow_joint"), "listed twice");
  CHECK_REFUSED(with("  - waist_yaw_joint", "  - waist_roll_joint"), "unknown joint");

  // Valid files that do not belong to this policy.
  Config odd = with("99.09843, 99.09843, 40.179237,", "40.179237, 99.09843, 40.179237,");  // gains of machine type 4
  CHECK(reported(odd, training, "joint_stiffness of left_hip_pitch_joint") && reported(odd, training, "joint_stiffness of right_hip_pitch_joint"));
  odd = config;
  odd.joint_damping[22] = std::nextafter(odd.joint_damping[22], 1.0F);
  CHECK(reported(odd, training, "joint_damping of right_wrist_roll_joint"));
  odd = config;
  std::swap(odd.default_joint_pos[14], odd.default_joint_pos[19]);  // left and right exchanged
  CHECK(reported(odd, training, "default_joint_pos of left_shoulder_roll_joint"));
  odd = config;
  std::swap(odd.leg_joint_order[0], odd.leg_joint_order[1]);
  CHECK(reported(odd, training, "leg_joint_order"));
  odd = config;
  odd.history_length = 4;
  CHECK(reported(odd, training, "history_length"));
  odd = config;
  odd.action_scale = 0.25;
  CHECK(reported(odd, training, "action_scale"));
  odd = config;
  odd.gait_phase_period_s = 0.5;
  CHECK(reported(odd, training, "gait_phase_period_s"));
  odd = config;
  odd.vx_range[1] = 2;
  CHECK(reported(odd, training, "vx_range"));

  // Exports that are incomplete or of another policy.
  CHECK_REFUSED(g1::load_yaml("/nonexistent.json"), "cannot read");
  CHECK_REFUSED(g1::differences_from_training(config, export_with("\"stiffness\"", "\"x\"")), "cannot be used");
  CHECK(reported(config, export_with("139.0", "88.0"), "machine type"));
  CHECK(reported(config, export_with("\"arm\": 264", "\"arm\": 282"), "observation size, arm"));
  CHECK(reported(config, export_with("\"leg\": 282", "\"leg\": 264"), "observation size, leg"));
  YAML::Node changed = g1::load_yaml(config.training_export_path);
  changed["joints"]["articulation_names"][22] = "another_joint";
  CHECK_REFUSED(g1::differences_from_training(config, changed), "not those of this robot");
  changed = g1::load_yaml(config.training_export_path);
  changed["joints"]["articulation_names"].push_back("another_joint");
  CHECK_REFUSED(g1::differences_from_training(config, changed), "not those of this robot");
  changed = g1::load_yaml(config.training_export_path);
  changed["joints"]["articulation_names"] = std::vector<std::string>{};
  changed.remove("actuator");
  CHECK_REFUSED(g1::differences_from_training(config, changed), "not those of this robot");
  odd = config;
  odd.default_joint_pos[0] = -3;  // the same in both, but the joint cannot go there
  changed = g1::load_yaml(config.training_export_path);
  changed["actuator"]["default_joint_pos"][0] = -3;
  CHECK(g1::differences_from_training(odd, changed).size() == 1 && reported(odd, changed, "outside the position limits"));
  changed["actuator"]["pos_limits"][0] = YAML::Load("[-.inf, .inf]");
  CHECK(reported(odd, changed, "outside the position limits"));
  changed["actuator"]["pos_limits"][0] = YAML::Load("[-3, 3, .inf]");
  CHECK_REFUSED(g1::differences_from_training(odd, changed), "2 entries");
  changed["actuator"]["pos_limits"][0] = YAML::Load("{0: -3, 1: 3}");
  CHECK_REFUSED(g1::differences_from_training(odd, changed), "cannot be used");
  return test_result("test_config");
}
