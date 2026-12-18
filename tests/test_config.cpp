// The configuration file: mistakes in it are refused. Whether its values are those of the training is not checked
// (researcher's decision, 2026-12-18).
#include <algorithm>
#include <cmath>
#include <set>
#include <string>

#include "check.hpp"
#include "config.hpp"

namespace {

using g1::Config;

const std::string kFile = SOURCE_DIR "/config/g1_23dof.yaml";

// Loads the file with one text replaced (`text`: instead of the file).
Config with(const std::string& from, const std::string& to, const std::string& text = read_file(kFile)) {
  const std::string path = write_file("g1_test_config.yaml", replaced(text, from, to));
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

  // ---- The file says what it seems to say: YAML would silently ignore a second document and a repeated key
  const auto documents = YAML::LoadAllFromFile(kFile);
  CHECK(documents.size() == 1);
  std::set<std::string> keys;
  for (const auto& setting : documents[0]) CHECK(keys.insert(setting.first.as<std::string>()).second);

  // ---- Simulation is the default, and hardware mode is never chosen by accident
  CHECK(!config.hardware);
  for (const std::string wrong : {"", "HW", "hardware", "true", "[hw]"}) {
    CHECK_REFUSED(with("\nmode: sim ", "\nmode: " + wrong + " "), "config: mode");
  }
  // The robot's interface may stay in the file (simulation ignores it); without one, mode hw is refused.
  const std::string file = read_file(kFile);
  const std::string no_interface =
      config.network_interface.empty()
          ? file
          : replaced(file, "\nnetwork_interface: \"" + config.network_interface + "\"", "\nnetwork_interface: \"\"");
  CHECK_REFUSED(with("\nmode: sim ", "\nmode: hw ", no_interface), "needs a network_interface");

  // ---- Mistakes in the file
  CHECK_REFUSED(g1::load_config("/nonexistent.yaml"), "bad file");  // yaml-cpp 0.6 (Ubuntu 20.04) names no path
  CHECK_REFUSED(with("vx_range: [0.0, 1.5]", "vx_range: [0.0, 1.5"), "yaml-cpp: error at line");
  CHECK_REFUSED(with("control_frequency_hz: 100", "control_frequency_hz: 50"), "100 Hz");
  for (const auto& key : keys) CHECK_REFUSED(with("\n" + key + ":", "\nx_" + key + ":"), "config: " + key + ": ");
  CHECK_REFUSED(with("history_length: 5", "history_length: 5.5"), "config: history_length: ");
  CHECK_REFUSED(with("0.0, 0.2182, 0.0, 1.309, 0.0,", "0.0, 0.2182, 0.0, 1.309,"), "config: default_joint_pos: ");  // 22 values
  CHECK_REFUSED(with("wz_range: [-1.0, 1.0]", "wz_range: [1.0]"), "config: wz_range: ");
  CHECK_REFUSED(with("0.0, 0.2182, 0.0, 1.309, 0.0,", "0.0, .nan, 0.0, 1.309, 0.0,"), "gain of left_shoulder_roll_joint");
  CHECK_REFUSED(with("99.09843, 99.09843, 40.179237,", "99.09843, -99.09843, 40.179237,"), "gain of left_hip_roll_joint");
  CHECK_REFUSED(with("6.3088017, 6.3088017, 2.5578897,", "6.3088017, 0.0, 2.5578897,"), "gain of left_hip_roll_joint");
  CHECK_REFUSED(with("  - waist_yaw_joint\n", ""), "every joint once");
  CHECK_REFUSED(with("  - waist_yaw_joint", "  - left_elbow_joint"), "every joint once");
  CHECK_REFUSED(with("  - waist_yaw_joint", "  - waist_roll_joint"), "unknown joint waist_roll_joint");
  return test_result("test_config");
}
