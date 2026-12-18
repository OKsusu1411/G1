// Observation history, action -> target and the policy file of the configuration (a missing one is a failure).
#include <algorithm>
#include <cmath>

#include "check.hpp"
#include "config.hpp"
#include "policy.hpp"

using namespace g1;

namespace {
void check_policy(const Config& config) {
  // ---- History: a changing command must show up in the right frame; frames before the episode are zero
  ObservationBuilder builder(config);
  const auto changing = [](int k) {
    const auto v = static_cast<float>(k + 1);
    return VelocityCommand{0.1F * v, 0.01F * v, -0.05F * v};
  };
  RobotState upright;
  upright.quaternion = {1, 0, 0, 0};
  for (int k = 0; k < 8; ++k) {
    const auto& observation = builder.step(upright, changing(k));
    for (std::size_t agent = 0; agent < 2; ++agent) {
      for (int f = 0; f < 6; ++f) {  // frame 0: step k; frames 1 to 5: steps k-5 to k-1
        const int step = f == 0 ? k : k - 6 + f;
        const VelocityCommand expected = step < 0 ? VelocityCommand{} : changing(step);
        const std::size_t at = agent * 264 + static_cast<std::size_t>(f) * (agent == 0 ? 44 : 47) + 6;
        CHECK(observation[at] == expected.vx && observation[at + 1] == expected.vy && observation[at + 2] == expected.wz);
      }
    }
  }

  // ---- Action -> target: each action moves its own joint only, also far beyond the joint limits (no clamp)
  for (int entry = 0; entry < kJoints; ++entry) {
    Action action{};
    action[entry] = 20;
    const JointArray target = action_to_target(config, action);
    const int joint = entry < 11 ? config.arm_joint_order[entry] : config.leg_joint_order[entry - 11];
    for (int i = 0; i < kJoints; ++i) CHECK_NEAR(target[i], config.default_joint_pos[i] + (i == joint ? 10 : 0), 1e-6);
  }

  // ---- Failures of the inference reach the caller
  Policy failing(config, [](const auto&) -> Action { throw std::runtime_error("broken"); });
  CHECK_REFUSED(failing.step(upright, {}), "broken");
  Policy not_finite(config, [](const auto&) {
    Action action{};
    action[22] = NAN;
    return action;
  });
  CHECK_REFUSED(not_finite.step(upright, {}), "non-finite joint target");
  Config odd = config;
  odd.gait_phase_period_s = 1.005;
  CHECK_REFUSED(ObservationBuilder(odd), "whole number");

  // ---- The policy file
  // Which policy it is, is not checked: any network with these tensors is accepted (researcher's decision, 2026-12-18).
  if (!std::filesystem::exists(config.policy_path)) {
    CHECK(false);
    std::printf("the policy file %s is missing\n", config.policy_path.c_str());
    return;
  }
  odd = config;
  odd.policy_path = "/nonexistent.onnx";
  CHECK_REFUSED(OnnxRunner(odd), "nonexistent.onnx");
  odd = config;
  for (int wrong : {0, 4, 6}) {  // ONNX Runtime compares the tensors itself
    odd.history_length = wrong;
    CHECK_REFUSED(OnnxRunner(odd), "invalid dimensions for input");
  }
  // Files that are not the expected network: damaged, or the same network with another tensor name.
  const std::string network = read_file(config.policy_path);
  odd = config;
  odd.policy_path = write_file("g1_test_policy.onnx", network.substr(0, network.size() / 2));
  CHECK_REFUSED(OnnxRunner(odd), "");
  for (const std::string name : {"observations", "actions"}) {
    write_file("g1_test_policy.onnx", replaced(network, name, std::string(name.size(), 'x')));
    CHECK_REFUSED(OnnxRunner(odd), name == "actions" ? "Invalid output name" : "Invalid input name");
  }
  std::filesystem::remove(odd.policy_path);
  OnnxRunner onnx(config);
  CHECK_REFUSED(onnx.run(std::vector<float>(545)), "invalid dimensions for input");
  const Action action = onnx.run(std::vector<float>(546));
  CHECK(std::all_of(action.begin(), action.end(), [](float a) { return std::isfinite(a); }));
}

}  // namespace

int main() {
  check_policy(load_config(SOURCE_DIR "/config/g1_23dof.yaml"));
  return test_result("test_policy");
}
