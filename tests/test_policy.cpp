// Observation, inference and action against 300 steps recorded from the training environment.
// Limits: observation 1e-5, action from the same observation 1e-5, target 1e-6 rad, whole chain 1e-4.
#include <algorithm>
#include <cmath>

#include "check.hpp"
#include "config.hpp"
#include "joint_command.hpp"
#include "policy.hpp"
#include "sha256.hpp"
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
}  // namespace

int main() {
  CHECK(sha256("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(sha256("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  CHECK(sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
        "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");

  const Config config = load_config(SOURCE_DIR "/config/g1_23dof.yaml");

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
    const JointArray target = make_policy_command(config, action_to_target(config, action)).q;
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
  CHECK_REFUSED(not_finite.step(upright, {}), "non-finite action");
  Config odd = config;
  odd.gait_phase_period_s = 1.005;
  CHECK_REFUSED(ObservationBuilder(odd), "whole number");

  // ---- The policy file
  need_file(config.policy_path);
  odd = config;
  odd.policy_path = "/nonexistent.onnx";
  CHECK_REFUSED(OnnxRunner(odd), "cannot read");
  odd = config;
  odd.training_export_path = "/nonexistent.json";
  CHECK_REFUSED(OnnxRunner(odd), "in the training export unknown");
  odd = config;
  odd.history_length = 4;
  CHECK_REFUSED(OnnxRunner(odd), "shape of input");
  // The same network with another tensor name: refused because of its hash, and with a matching export because of the name.
  const std::string network = read_file(config.policy_path);
  const std::string trained = read_file(config.training_export_path);
  for (const std::string name : {"observations", "actions"}) {
    const std::string renamed = replaced(network, name, std::string(name.size(), 'x'));
    odd = config;
    odd.policy_path = write_file("g1_test_policy.onnx", renamed);
    CHECK_REFUSED(OnnxRunner(odd), "sha256");
    odd.training_export_path = write_file("g1_test_policy.json", replaced(trained, sha256(network), sha256(renamed)));
    CHECK_REFUSED(OnnxRunner(odd), name == "actions" ? "output name" : "input name");
    std::filesystem::remove(odd.policy_path);
    std::filesystem::remove(odd.training_export_path);
  }
  OnnxRunner onnx(config);
  CHECK_REFUSED(onnx.run(std::vector<float>(545)), "size mismatch");

  // ---- Recorded steps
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

  Policy policy(config, [&](const std::vector<float>& observation) { return onnx.run(observation); });
  for (int pass = 0; pass < 2; ++pass) {  // the second pass starts with a reset in the middle of an episode
    Worst observation, action, target, chain;
    float largest = 0;
    builder.reset();
    policy.reset();
    for (int k = 0; k < samples.rows; ++k) {
      const auto& built = builder.step(state(k), command(k));
      const float* recorded = samples["obs"].row(k);
      CHECK(built.size() == 546);
      for (std::size_t i = 0; i < built.size(); ++i) observation.add(built[i], recorded[i]);
      builder.set_previous_action(recorded_action(k));

      const Action from_recorded = onnx.run(std::vector<float>(recorded, recorded + 546));
      const JointArray q_target = action_to_target(config, recorded_action(k));
      const PolicyOutput output = policy.step(state(k), command(k));  // feeds back its own actions
      for (int i = 0; i < kJoints; ++i) {
        action.add(from_recorded[i], samples["action_onnx"].row(k)[i]);
        action.add(from_recorded[i], samples["action_torch"].row(k)[i]);
        target.add(q_target[i], samples["target"].row(k)[i]);
        chain.add(output.action[i], samples["action_onnx"].row(k)[i]);
        largest = std::max(largest, std::fabs(output.action[i]));
      }
    }
    std::printf("max difference: observation %.2e, action %.2e, target %.2e rad, whole chain %.2e (largest action %.2f)\n",
                observation.value, action.value, target.value, chain.value, largest);
    CHECK(observation.value <= 1e-5);
    CHECK(action.value <= 1e-5);
    CHECK(target.value <= 1e-6);
    CHECK(chain.value <= 1e-4);
    CHECK(largest > 1);  // not a comparison of zeros
  }
  return test_result("test_policy");
}
