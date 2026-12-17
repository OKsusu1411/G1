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

bool reported(const Config& config, const std::string& what) {
  const auto found = g1::differences_from_training(config);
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
  for (const auto& difference : g1::differences_from_training(config)) {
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
  CHECK_REFUSED(with("history_length: 5", "history_length: 0"), "history_length must be > 0");
  CHECK_REFUSED(with("action_scale: 0.5", "action_scale: half"), "action_scale is missing or has the wrong type");
  CHECK_REFUSED(with("action_scale: 0.5", "action_scale: .nan"), "action_scale must be > 0");
  CHECK_REFUSED(with("gait_phase_period_s: 1.0", "gait_phase_period_s: .inf"), "gait_phase_period_s must be > 0");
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
  odd.training_export_path = config.training_export_path;  // the changed copy is in another folder
  CHECK(reported(odd, "joint_stiffness of left_hip_pitch_joint") && reported(odd, "joint_stiffness of right_hip_pitch_joint"));
  odd = config;
  odd.joint_damping[22] = std::nextafter(odd.joint_damping[22], 1.0F);
  CHECK(reported(odd, "joint_damping of right_wrist_roll_joint"));
  odd = config;
  std::swap(odd.default_joint_pos[14], odd.default_joint_pos[19]);  // left and right exchanged
  CHECK(reported(odd, "default_joint_pos of left_shoulder_roll_joint"));
  odd = config;
  std::swap(odd.leg_joint_order[0], odd.leg_joint_order[1]);
  CHECK(reported(odd, "leg_joint_order"));
  odd = config;
  odd.history_length = 4;
  CHECK(reported(odd, "history_length"));
  odd = config;
  odd.action_scale = 0.25;
  CHECK(reported(odd, "action_scale"));
  odd = config;
  odd.gait_phase_period_s = 0.5;
  CHECK(reported(odd, "gait_phase_period_s"));
  odd = config;
  odd.vx_range[1] = 2;
  CHECK(reported(odd, "vx_range"));
  odd = config;
  odd.training_export_path = "/nonexistent.json";
  CHECK(reported(odd, "cannot be used"));
  odd.training_export_path = write_file("g1_test_export.json", replaced(read_file(config.training_export_path), "139.0", "88.0"));
  CHECK(reported(odd, "machine type"));  // the export of a policy for the other machine type
  std::filesystem::remove(odd.training_export_path);
  return test_result("test_config");
}
