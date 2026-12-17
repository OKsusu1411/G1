#include "policy.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g1 {
namespace {

constexpr const char* kInputName = "observations";
constexpr const char* kOutputName = "actions";

// Both agents: current frame and history, each with 11 common entries and q, dq, previous action of every joint.
int observation_size(const Config& config) { return (1 + config.history_length) * (2 * 11 + 3 * kJoints); }

}  // namespace

// ---------------------------------------------------------------------------------------------- ObservationBuilder

ObservationBuilder::ObservationBuilder(const Config& config)
    : q_default_(config.default_joint_pos), history_frames_(static_cast<std::size_t>(config.history_length)) {
  agents_[0].joints = config.arm_joint_order;
  agents_[1].joints = config.leg_joint_order;
  agents_[1].first_action = agents_[0].joints.size();

  // The phase is counted in whole steps, so that it does not drift over a long run.
  const double steps = config.gait_phase_period_s * config.control_frequency_hz;
  steps_per_period_ = static_cast<int>(std::lround(steps));
  if (steps_per_period_ < 1 || std::fabs(steps - steps_per_period_) > 1e-6) {
    throw std::runtime_error("gait_phase_period_s is not a whole number of control cycles");
  }
  observation_.reserve(static_cast<std::size_t>(observation_size(config)));
  reset();
}

void ObservationBuilder::reset() {
  phase_step_ = 0;
  previous_action_.fill(0);
  for (Agent& agent : agents_) agent.history.assign(history_frames_ * (11 + 3 * agent.joints.size()), 0.0F);
}

const std::vector<float>& ObservationBuilder::step(const RobotState& state, const VelocityCommand& command) {
  const auto gravity = projected_gravity(state.quaternion);
  // The training adds 1/100 to the phase in float32 and resets it every 100 steps; this differs by less than 1e-6.
  const double angle = 2 * 3.14159265358979323846 * phase_step_ / steps_per_period_;
  phase_step_ = (phase_step_ + 1) % steps_per_period_;

  observation_.clear();
  for (Agent& agent : agents_) {  // each agent sees only its own joints, but the same base quantities
    const auto frame_start = static_cast<std::ptrdiff_t>(observation_.size());
    const auto add = [&](double value) { observation_.push_back(static_cast<float>(value)); };
    for (float value : state.gyro) add(value);
    for (double value : gravity) add(value);
    add(command.vx);
    add(command.vy);
    add(command.wz);
    add(std::sin(angle));
    add(std::cos(angle));
    for (int joint : agent.joints) observation_.push_back(state.q[joint] - q_default_[joint]);
    for (int joint : agent.joints) observation_.push_back(state.dq[joint]);
    for (std::size_t i = 0; i < agent.joints.size(); ++i) {
      observation_.push_back(previous_action_[agent.first_action + i]);
    }
    const auto frame_size = static_cast<std::ptrdiff_t>(observation_.size()) - frame_start;
    observation_.insert(observation_.end(), agent.history.begin(), agent.history.end());
    // The current frame goes into the history only now: the network gets it once, in front of the earlier ones.
    // Drop the oldest frame, append the current one.
    std::copy(agent.history.begin() + frame_size, agent.history.end(), agent.history.begin());
    std::copy_n(observation_.begin() + frame_start, frame_size, agent.history.end() - frame_size);
  }
  return observation_;
}

// ------------------------------------------------------------------------------------------------------ OnnxRunner

OnnxRunner::OnnxRunner(const Config& config) {
  Ort::SessionOptions options;
  options.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED);
  options.SetIntraOpNumThreads(1);  // a small network: worker threads would only add jitter
  options.SetInterOpNumThreads(1);
  session_ = Ort::Session(env_, config.policy_path.c_str(), options);
  // The first run is slow, so it must not happen in the control loop. It also proves the tensor contract: ONNX Runtime
  // compares names, types and shapes with the tensors that run() passes.
  run(std::vector<float>(static_cast<std::size_t>(observation_size(config))));
}

Action OnnxRunner::run(const std::vector<float>& observation) {
  Action action{};
  const std::array<std::int64_t, 2> input_shape = {1, static_cast<std::int64_t>(observation.size())};
  const std::array<std::int64_t, 2> output_shape = {1, kJoints};
  // ONNX Runtime does not write to inputs; its C++ interface only lacks the const version.
  const Ort::Value input = Ort::Value::CreateTensor<float>(memory_, const_cast<float*>(observation.data()),
                                                           observation.size(), input_shape.data(), 2);
  Ort::Value output = Ort::Value::CreateTensor<float>(memory_, action.data(), action.size(), output_shape.data(), 2);
  session_.Run(Ort::RunOptions{nullptr}, &kInputName, &input, 1, &kOutputName, &output, 1);
  return action;
}

// ---------------------------------------------------------------------------------------------------------- Policy

// The policy lists its joints by agent, with left and right alternating; the robot side uses kJointNames order.
JointArray action_to_target(const Config& config, const Action& action) {
  JointArray q_target{};
  const auto scale = static_cast<float>(config.action_scale);
  std::size_t entry = 0;
  for (const auto* joints : {&config.arm_joint_order, &config.leg_joint_order}) {
    for (int joint : *joints) {
      q_target[joint] = config.default_joint_pos[joint] + scale * action[entry++];
    }
  }
  return q_target;
}

Policy::Policy(const Config& config, Inference inference)
    : config_(config), observation_(config), inference_(std::move(inference)) {}

JointArray Policy::step(const RobotState& state, const VelocityCommand& command) {
  const Action action = inference_(observation_.step(state, command));
  const JointArray q_target = action_to_target(config_, action);
  // Every target depends on one action, so this finds a NaN in the action as well as an overflow in the scaling.
  if (!std::all_of(q_target.begin(), q_target.end(), [](float q) { return std::isfinite(q); })) {
    throw std::runtime_error("non-finite joint target");
  }
  observation_.set_previous_action(action);  // raw, before scaling, as in the training
  return q_target;
}

}  // namespace g1
