// Observation, action -> target and the policy file. Argument: basic or reference.
// - basic: needs the policy file of the configuration; a missing one is a failure.
// - reference: 300 steps recorded from the training environment (tests/data/o2_samples.bin, not in the repository):
//   the observation built from the recorded state (limit 1e-5) and the target from the recorded action (1e-6 rad).
//   Without the file it is reported as "Skipped".
#include <algorithm>
#include <cmath>

#include "check.hpp"
#include "config.hpp"
#include "policy.hpp"
#include "training_samples.hpp"

using namespace g1;

namespace {
struct Worst {  // largest difference so far; NaN counts as infinite
  double value = 0;
  void add(double a, double b) {
    const double d = std::fabs(a - b);
    value = std::isfinite(d) ? std::max(value, d) : INFINITY;
  }
};

void basic(const Config& config) {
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

// Recorded steps of the training environment: the observation built from the recorded state, and the joint target from
// the recorded action. Both do not depend on the policy. Its actions are not compared any more.
void reference(const Config& config) {
  const std::string sample_file = SOURCE_DIR "/tests/data/o2_samples.bin";
  need_file(sample_file);
  const auto samples = TrainingSamples::load(sample_file);
  CHECK(samples.rows == 300);
  for (int i = 0; i < kJoints; ++i) CHECK(samples.joints[i] == kJointNames[i]);
  const auto state = [&](int k) {
    RobotState s;
    std::copy_n(samples["quat_wxyz"].row(k), 4, s.quaternion.begin());
    std::copy_n(samples["gyro"].row(k), 3, s.gyro.begin());
    std::copy_n(samples["q"].row(k), kJoints, s.q.begin());
    std::copy_n(samples["dq"].row(k), kJoints, s.dq.begin());
    return s;
  };
  const auto command = [&](int k) {
    const float* c = samples["command"].row(k);
    return VelocityCommand{c[0], c[1], c[2]};
  };
  const auto recorded_action = [&](int k) {
    Action action;
    std::copy_n(samples["action_onnx"].row(k), kJoints, action.begin());
    return action;
  };

  ObservationBuilder builder(config);
  for (int pass = 0; pass < 2; ++pass) {  // the second pass starts with a reset in the middle of an episode
    Worst observation, target;
    builder.reset();
    for (int k = 0; k < samples.rows; ++k) {
      const auto& built = builder.step(state(k), command(k));
      const float* recorded = samples["obs"].row(k);
      CHECK(built.size() == 546);
      for (std::size_t i = 0; i < built.size(); ++i) observation.add(built[i], recorded[i]);
      builder.set_previous_action(recorded_action(k));
      const JointArray q_target = action_to_target(config, recorded_action(k));
      for (int i = 0; i < kJoints; ++i) target.add(q_target[i], samples["target"].row(k)[i]);
    }
    std::printf("max difference: observation %.2e, target %.2e rad\n", observation.value, target.value);
    CHECK(observation.value <= 1e-5);
    CHECK(target.value <= 1e-6);
  }
}

}  // namespace

int main(int argc, char** argv) {
  const std::string part = argc == 2 ? argv[1] : "";
  const Config config = load_config(SOURCE_DIR "/config/g1_23dof.yaml");
  if (part == "basic") basic(config);
  else if (part == "reference") reference(config);
  else CHECK(false);
  return test_result(("test_policy " + part).c_str());
}
