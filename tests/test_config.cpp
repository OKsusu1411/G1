// The configuration file: correct as it is, every kind of mistake refused, and equal to the export of the training.
#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>

#include "check.hpp"
#include "config.hpp"

namespace {

std::string original;

// The file with one text replaced; the text must be there.
std::string with(const std::string& from, const std::string& to) {
  std::string text = original;
  const auto at = text.find(from);
  CHECK(at != std::string::npos);
  if (at != std::string::npos) text.replace(at, from.size(), to);
  return text;
}

bool reported(const g1::Config& config, const std::string& what) {
  const auto found = g1::differences_from_training(config);
  return std::any_of(found.begin(), found.end(), [&](const auto& text) { return text.find(what) != std::string::npos; });
}

}  // namespace

int main() {
  const std::string path = SOURCE_DIR "/config/g1_23dof.yaml";
  std::stringstream content;
  content << std::ifstream(path).rdbuf();
  original = content.str();

  const g1::Config config = g1::Config::load(path);
  CHECK(config.mode_machine == 10);
  CHECK_NEAR(config.control.period_s, 0.01, 0);
  CHECK(config.joints[0].name == "left_hip_pitch_joint");
  CHECK_NEAR(config.joints[0].kp, 99.09842681884766, 0);  // machine type 10; type 4 would be 40.179
  CHECK(config.joints[22].name == "right_wrist_roll_joint");
  CHECK(config.policy.obs_size() == 546);
  CHECK(config.policy.arm_joints.front() == 12);  // waist yaw comes first in the arm agent
  CHECK(config.policy.leg_joints[0] == 0 && config.policy.leg_joints[1] == 6);  // left, right alternate

  // Every value equals the export of the training.
  for (const auto& difference : g1::differences_from_training(config)) {
    std::printf("difference: %s\n", difference.c_str());
    CHECK(false);
  }

  // Mistakes in the file.
  using g1::Config;
  CHECK_REFUSED(Config::load("/nonexistent.yaml"), "cannot open");
  CHECK_REFUSED(Config::parse("robot: ["), "YAML syntax");
  CHECK_REFUSED(Config::parse(with("mode_machine: 10", "mode_machine: 4")), "robot.mode_machine");
  CHECK_REFUSED(Config::parse(with("mode_pr: 0", "mode_pr: 1")), "robot.mode_pr");
  CHECK_REFUSED(Config::parse(with("hardware_domain: 0", "hardware_domain: 1")), "robot.hardware_domain");
  CHECK_REFUSED(Config::parse(with("frequency_hz: 100", "frequency_hz: 50")), "control.frequency_hz");
  CHECK_REFUSED(Config::parse(with("state_timeout_s: 0.02 ", "state_timeout: 0.02 ")), "control.state_timeout");
  CHECK_REFUSED(Config::parse(with("state_timeout_s: 0.02 ", "")), "missing key control.state_timeout_s");
  CHECK_REFUSED(Config::parse(with("command_timeout_s: 0.03", "command_timeout_s: .inf")), "command_timeout_s is not finite");
  CHECK_REFUSED(Config::parse(with("command_timeout_s: 0.03", "command_timeout_s: -0.03")), "command_timeout_s must be 0.03");
  CHECK_REFUSED(Config::parse(with("passive_kd: 3.0", "passive_kd: soft")), "passive_kd is not a number");
  CHECK_REFUSED(Config::parse(with("passive_kd: 3.0", "passive_kd: 3.0\n  passive_kd: 4.0")), "duplicate key fsm.passive_kd");
  CHECK_REFUSED(Config::parse(with("state_timeout_s: 0.02", "state_timeout_s: 2")), "reviewed safety value");
  CHECK_REFUSED(Config::parse(with("first_command_timeout_s: 0.02", "first_command_timeout_s: 2")), "reviewed safety value");
  CHECK_REFUSED(Config::parse(with("max_tilt_rad: 1.0", "max_tilt_rad: 4.0")), "reviewed safety value");
  CHECK_REFUSED(Config::parse(with("passive_kd: 3.0", "passive_kd: 30.0")), "reviewed safety value");
  CHECK_REFUSED(Config::parse(with("fixstand_duration_s: 3.0", "fixstand_duration_s: 0.1")), "reviewed safety value");
  CHECK_REFUSED(Config::parse(with("exit_damping_s: 2.0", "exit_damping_s: 0.1")), "reviewed safety value");
  CHECK_REFUSED(Config::parse(with("slot: 22,", "slot: 23,")), "right_shoulder_pitch_joint.slot");
  CHECK_REFUSED(Config::parse(with("name: left_hip_pitch_joint,", "name: right_hip_pitch_joint,")), "must be left_hip_pitch_joint");
  CHECK_REFUSED(Config::parse(with("effort_limit: 139.0", "effort_limit: 88.0")), "hip pitch effort_limit");
  CHECK_REFUSED(Config::parse(with("q_default: -0.08730000257492065", "q_default: -3.0")), "outside position_limit");
  CHECK_REFUSED(Config::parse(with("      - waist_yaw_joint\n", "")), "all 23 joints");
  CHECK_REFUSED(Config::parse(with("      - waist_yaw_joint", "      - left_elbow_joint")), "listed twice");
  CHECK_REFUSED(Config::parse(with("      - waist_yaw_joint", "      - waist_roll_joint")), "unknown joint");
  CHECK_REFUSED(Config::parse(with("history: 5", "history: 4")), "observation_size");
  CHECK_REFUSED(Config::parse(with("sha256: 7", "sha256: X")), "policy.sha256");

  // Valid files that do not belong to this policy.
  Config odd = config;
  odd.joints[0].kp = 40.179237365722656;
  CHECK(reported(odd, "left_hip_pitch_joint kp"));
  odd = config;
  odd.joints[22].position_limit[1] += 1e-6;
  CHECK(reported(odd, "right_wrist_roll_joint position_limit"));
  odd = config;
  std::swap(odd.policy.leg_joints[0], odd.policy.leg_joints[1]);
  CHECK(reported(odd, "policy joint order, leg"));
  odd = config;
  odd.policy.sha256 = std::string(64, 'a');  // another policy with its own correct hash, but not its export
  CHECK(reported(odd, "policy file"));
  odd = config;
  odd.policy.action_scale = 0.25;
  CHECK(reported(odd, "action scale"));
  odd = config;
  odd.policy.training_spec = "/nonexistent.json";
  CHECK(reported(odd, "cannot be used"));
  return test_result("test_config");
}
