#include "policy.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include "sha256.hpp"

namespace g1 {

// ---------------------------------------------------------------------------------------------- ObservationBuilder

ObservationBuilder::ObservationBuilder(const Config& config)
    : history_frames_(static_cast<std::size_t>(config.policy.history)) {
  agents_[0].joints = config.policy.arm_joints;
  agents_[1].joints = config.policy.leg_joints;
  agents_[1].first_action = agents_[0].joints.size();
  for (int i = 0; i < kJoints; ++i) q_default_[i] = static_cast<float>(config.joints[i].q_default);

  const double steps = config.policy.phase_period_s / config.control.period_s;
  steps_per_period_ = static_cast<int>(std::lround(steps));
  if (steps_per_period_ < 1 || std::fabs(steps - steps_per_period_) > 1e-6) {
    throw std::runtime_error("policy.phase_period_s is not a whole number of control cycles");
  }
  observation_.reserve(static_cast<std::size_t>(config.policy.obs_size()));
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
  for (Agent& agent : agents_) {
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
    // history: drop the oldest frame, append the current one
    std::copy(agent.history.begin() + frame_size, agent.history.end(), agent.history.begin());
    std::copy_n(observation_.begin() + frame_start, frame_size, agent.history.end() - frame_size);
  }
  return observation_;
}

// ------------------------------------------------------------------------------------------------------ OnnxRunner

namespace {
void check_tensor(const Ort::TypeInfo& info, std::int64_t size, const std::string& name) {
  if (info.GetONNXType() != ONNX_TYPE_TENSOR) throw std::runtime_error("onnx: " + name + " is not a tensor");
  const auto tensor = info.GetTensorTypeAndShapeInfo();
  if (tensor.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
    throw std::runtime_error("onnx: " + name + " is not float32");
  }
  const auto shape = tensor.GetShape();
  if (shape.size() != 2 || !(shape[0] == -1 || shape[0] == 1) || shape[1] != size) {
    throw std::runtime_error("onnx: the shape of " + name + " is not [batch, " + std::to_string(size) + "]");
  }
}
}  // namespace

OnnxRunner::OnnxRunner(const PolicyConfig& config)
    : input_(config.input), output_(config.output), observation_size_(config.obs_size()) {
  // The hash is taken from the same bytes that are loaded, so the file cannot change in between.
  std::ifstream file(config.onnx, std::ios::binary);
  if (!file) throw std::runtime_error("onnx: cannot read " + config.onnx);
  const std::string bytes(std::istreambuf_iterator<char>(file), {});
  const std::string hash = sha256(bytes);
  if (hash != config.sha256) {
    throw std::runtime_error("onnx: sha256 of " + config.onnx + " is " + hash + ", configured is " + config.sha256);
  }

  Ort::SessionOptions options;
  options.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED);
  options.SetIntraOpNumThreads(1);  // a small network: worker threads would only add jitter
  options.SetInterOpNumThreads(1);
  session_ = Ort::Session(env_, bytes.data(), bytes.size(), options);

  if (session_.GetInputCount() != 1 || session_.GetOutputCount() != 1) {
    throw std::runtime_error("onnx: expected one input and one output");
  }
  Ort::AllocatorWithDefaultOptions allocator;
  if (session_.GetInputNameAllocated(0, allocator).get() != input_) throw std::runtime_error("onnx: input name");
  if (session_.GetOutputNameAllocated(0, allocator).get() != output_) throw std::runtime_error("onnx: output name");
  check_tensor(session_.GetInputTypeInfo(0), observation_size_, "input");
  check_tensor(session_.GetOutputTypeInfo(0), kJoints, "output");
  // The first run is slow: it must not happen in the control loop.
  const Action action = run(std::vector<float>(static_cast<std::size_t>(observation_size_)));
  if (!std::all_of(action.begin(), action.end(), [](float a) { return std::isfinite(a); })) {
    throw std::runtime_error("onnx: the output for a zero observation is not finite");
  }
}

Action OnnxRunner::run(const std::vector<float>& observation) {
  if (static_cast<std::int64_t>(observation.size()) != observation_size_) {
    throw std::runtime_error("onnx: observation size mismatch");
  }
  Action action{};
  const std::array<std::int64_t, 2> input_shape = {1, observation_size_}, output_shape = {1, kJoints};
  // ONNX Runtime does not write to inputs; its C++ interface only lacks the const version.
  const Ort::Value input = Ort::Value::CreateTensor<float>(memory_, const_cast<float*>(observation.data()),
                                                           observation.size(), input_shape.data(), 2);
  Ort::Value output = Ort::Value::CreateTensor<float>(memory_, action.data(), action.size(), output_shape.data(), 2);
  const char* input_name = input_.c_str();
  const char* output_name = output_.c_str();
  session_.Run(Ort::RunOptions{nullptr}, &input_name, &input, 1, &output_name, &output, 1);
  return action;
}

// ---------------------------------------------------------------------------------------------------------- Policy

JointArray action_to_target(const Config& config, const Action& action) {
  JointArray q_target{};
  const auto scale = static_cast<float>(config.policy.action_scale);
  std::size_t entry = 0;
  for (const auto* joints : {&config.policy.arm_joints, &config.policy.leg_joints}) {
    for (int joint : *joints) {
      q_target[joint] = static_cast<float>(config.joints[joint].q_default) + scale * action[entry++];
    }
  }
  return q_target;
}

Policy::Policy(const Config& config, Inference inference)
    : config_(config), observation_(config), inference_(std::move(inference)) {}

PolicyOutput Policy::step(const RobotState& state, const VelocityCommand& command) {
  PolicyOutput output;
  const std::int64_t start = now_ns();
  const std::vector<float>& observation = observation_.step(state, command);
  const std::int64_t built = now_ns();
  output.action = inference_(observation);
  output.observation_ns = built - start;
  output.inference_ns = now_ns() - built;

  // Every target depends on one action, so this finds a NaN in the action as well as an overflow in the scaling.
  output.q_target = action_to_target(config_, output.action);
  if (!std::all_of(output.q_target.begin(), output.q_target.end(), [](float q) { return std::isfinite(q); })) {
    throw std::runtime_error("non-finite action");
  }
  observation_.set_previous_action(output.action);  // raw, before scaling, as in the training
  return output;
}

}  // namespace g1
