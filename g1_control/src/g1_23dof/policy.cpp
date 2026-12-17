#include "policy.hpp"
#include "yaml_handler.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <stdexcept>

namespace g1 {
namespace {

// Rotate world down into the pelvis frame using the w, x, y, z IMU quaternion.
std::array<float, 3> projected_gravity(const std::array<float, 4>& quaternion) {
  const double w = quaternion[0];
  const double x = quaternion[1];
  const double y = quaternion[2];
  const double z = quaternion[3];
  const double norm = std::sqrt(w * w + x * x + y * y + z * z);
  if (!(norm >= 0.9 && norm <= 1.1)) {
    throw std::runtime_error("Invalid pelvis IMU quaternion norm");
  }
  const double nw = w / norm;
  const double nx = x / norm;
  const double ny = y / norm;
  const double nz = z / norm;
  return {static_cast<float>(-2 * (nx * nz - nw * ny)),
          static_cast<float>(-2 * (ny * nz + nw * nx)),
          static_cast<float>(-(1 - 2 * (nx * nx + ny * ny)))};
}

std::size_t tensor_width(const Ort::TypeInfo& info) {
  if (info.GetONNXType() != ONNX_TYPE_TENSOR) {
    throw std::runtime_error("Expected an ONNX tensor");
  }
  const auto tensor = info.GetTensorTypeAndShapeInfo();
  const auto dims = tensor.GetShape();
  if (tensor.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || dims.size() != 2 ||
      (dims[0] != -1 && dims[0] != 1) || dims[1] <= 0 ||
      static_cast<std::uint64_t>(dims[1]) > std::numeric_limits<std::size_t>::max()) {
    throw std::runtime_error("Unexpected ONNX tensor type or shape");
  }
  return static_cast<std::size_t>(dims[1]);
}

}  // namespace

ControlTiming load_control_timing(const YAML::Node& config) {
  const double frequency_hz = load_setting<double>(config, "control_frequency_hz");
  const int decimation = load_setting<int>(config, "policy_decimation");
  if (!std::isfinite(frequency_hz) || frequency_hz <= 0.0 || decimation < 1) {
    throw std::runtime_error("Expected positive control_frequency_hz and policy_decimation");
  }
  using ClockDuration = std::chrono::steady_clock::duration;
  const std::chrono::duration<double> period(1.0 / frequency_hz);
  if (period < ClockDuration{1} || period >= ClockDuration::max() / 2) {
    throw std::runtime_error("control_frequency_hz is outside the steady-clock range");
  }
  return {std::chrono::round<ClockDuration>(period), decimation, period * decimation};
}

ObservationBuilder::ObservationBuilder(const YAML::Node& config, std::size_t model_input_width) {
  const auto names = load_setting<std::vector<std::string>>(config, "joint_names");
  const std::set<std::string> unique_names(names.begin(), names.end());
  if (names.size() != joint_count || unique_names.size() != names.size() ||
      std::any_of(names.begin(), names.end(), [](const auto& name) {
        return name.find_first_not_of(" \t\r\n") == std::string::npos;
      })) {
    throw std::runtime_error("Expected unique non-empty joint_names in G1 compact order");
  }

  const YAML::Node groups = config["policy_joint_order"];
  if (!groups.IsDefined() || !groups.IsMap()) {
    throw std::runtime_error("Expected an arm/leg policy_joint_order mapping");
  }
  std::vector<bool> seen(names.size());
  std::size_t agent_index = 0;
  // ONNX packs the arm group, including the waist in the default YAML, before the leg group.
  for (const char* group : {"arm", "leg"}) {
    const auto indices = load_setting<std::vector<int>>(groups, group);
    if (indices.empty()) {
      throw std::runtime_error(std::string("Empty policy joint group: ") + group);
    }
    auto& joints = agents_[agent_index++].joints;
    for (const int index : indices) {
      if (index < 0 || static_cast<std::size_t>(index) >= names.size() || seen[index]) {
        throw std::runtime_error(std::string("Invalid or duplicate policy joint index for ") +
                                 group + ": " + std::to_string(index));
      }
      seen[index] = true;
      joints.push_back(static_cast<std::size_t>(index));
    }
  }
  if (std::find(seen.begin(), seen.end(), false) != seen.end()) {
    throw std::runtime_error("Expected policy joint groups to cover all joint_names");
  }

  const int history = load_setting<int>(config, "history_buffer_size");
  // Each frame starts with gyro, gravity, velocity command and two phase values.
  const std::size_t common_width = 3 + 3 + velocity_command_.size() + 2;
  const std::size_t frame_width = agents_.size() * common_width + 3 * names.size();
  if (history < 0 || model_input_width % frame_width != 0 ||
      model_input_width / frame_width != static_cast<std::size_t>(history) + 1) {
    throw std::runtime_error("Configured policy history and joints do not match ONNX input width");
  }
  observations_.resize(model_input_width);
  for (auto& agent : agents_) {
    agent.history.resize(history * (common_width + 3 * agent.joints.size()));
  }

  const auto timing = load_control_timing(config);
  const double phase_s = load_setting<double>(config, "policy_phase_period_s");
  const double steps = phase_s / timing.policy_period.count();
  const double rounded_steps = std::round(steps);
  if (!(rounded_steps >= 1.0 && rounded_steps <= std::numeric_limits<int>::max() &&
        std::abs(steps - rounded_steps) <= 1e-6)) {
    throw std::runtime_error("policy_phase_period_s must span a whole number of policy steps");
  }
  phase_steps_ = static_cast<int>(rounded_steps);

  load_setting(velocity_command_, config, "policy_velocity_command");
  if (!(velocity_command_[0] >= 0.0F && velocity_command_[0] <= 1.5F &&
        velocity_command_[1] == 0.0F && velocity_command_[2] >= -1.0F &&
        velocity_command_[2] <= 1.0F)) {
    throw std::runtime_error("Policy velocity command is outside the reference training range");
  }

  load_setting(q_default_, config, "natural_joint_pos");
  if (!std::all_of(q_default_.begin(), q_default_.end(), [](float value) { return std::isfinite(value); })) {
    throw std::runtime_error("Expected finite natural_joint_pos values");
  }
}

// Clear the phase, prior action and history before collecting a new sequence.
void ObservationBuilder::reset() {
  phase_step_ = 0;
  raw_previous_.fill(0.0F);
  for (auto& agent : agents_) {
    std::fill(agent.history.begin(), agent.history.end(), 0.0F);
  }
}

// Build one input from the current LowState and the stored per-agent observation histories.
std::vector<float>& ObservationBuilder::step(const JointState& state,
                                             const std::array<float, 4>& quaternion, 
                                             const std::array<float, 3>& gyro) {
  const auto gravity = projected_gravity(quaternion);
  // Both agents receive the same sin/cos pair. The phase advances once per policy step.
  const double angle = 2 * std::acos(-1.0) * phase_step_ / phase_steps_;
  // Per-frame common offsets [0, 3) are pelvis IMU angular velocity in rad/s.
  // [3, 6) holds unit gravity in pelvis coordinates from the same LowState.
  // [6, 9) holds the YAML command vx, vy in m/s and yaw rate in rad/s.
  // [9, 11) holds sin and cos of the phase set by policy_phase_period_s.
  const std::array<float, 11> common = {gyro[0], gyro[1], gyro[2], gravity[0], gravity[1],
      gravity[2], velocity_command_[0], velocity_command_[1], velocity_command_[2],
      static_cast<float>(std::sin(angle)), static_cast<float>(std::cos(angle))};

  // Default input ranges are arm [0, 264) and leg [264, 546).
  // Each agent contains its current frame first, then stored frames from oldest to newest.
  auto output = observations_.begin();
  std::size_t raw_offset = 0;
  for (auto& agent : agents_) {
    const auto frame_start = output;
    output = std::copy(common.begin(), common.end(), output);
    // N is the number of joints in this agent. Read q and dq in YAML policy_joint_order.
    const auto count = agent.joints.size();
    for (std::size_t i = 0; i < count; ++i) {
      const auto joint = agent.joints[i];
      // [11, 11 + N) is LowState joint position relative to natural_joint_pos in rad.
      output[i] = state.q[joint] - q_default_[joint];
      // [11 + N, 11 + 2N) is LowState joint velocity in rad/s, in policy_joint_order.
      output[count + i] = state.dq[joint];
      // [11 + 2N, 11 + 3N) is the previous unscaled ONNX action in the same agent order.
      output[2 * count + i] = raw_previous_[raw_offset + i];
    }
    raw_offset += count;
    output += 3 * count;
    const auto frame_end = output;
    if (!std::all_of(frame_start, frame_end, [](float value) { return std::isfinite(value); })) {
      throw std::runtime_error("Non-finite policy observation");
    }
    // Append old frames before saving the current frame for the next inference.
    output = std::copy(agent.history.begin(), agent.history.end(), output);
    if (!agent.history.empty()) {
      const auto width = frame_end - frame_start;
      std::rotate(agent.history.begin(), agent.history.begin() + width, agent.history.end());
      std::copy(frame_start, frame_end, agent.history.end() - width);
    }
  }
  phase_step_ = (phase_step_ + 1) % phase_steps_;
  return observations_;
}

// Keep raw actions for observation history and reorder a copy for joint-space PD.
PolicyAction ObservationBuilder::commit_action(const PolicyAction& raw_action) {
  raw_previous_ = raw_action;
  PolicyAction joint_action{};
  std::size_t offset = 0;
  for (const auto& agent : agents_) {
    for (const auto joint : agent.joints) {
      joint_action[joint] = raw_action[offset++];
    }
  }
  return joint_action;
}

OnnxRunner::OnnxRunner(const YAML::Node& config) {
  const auto device = load_setting<std::string>(config, "policy_device");
  const auto checkpoint_path = load_setting<std::string>(config, "policy_checkpoint_path");
  load_setting(input_name_, config, "policy_input_name");
  load_setting(output_name_, config, "policy_output_name");
  if (device != "cpu") {
    throw std::runtime_error("Expected CPU policy device");
  }

  Ort::SessionOptions options;
  options.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED);
  options.SetIntraOpNumThreads(1);
  options.SetInterOpNumThreads(1);
  session_ = Ort::Session(env_, checkpoint_path.c_str(), options);
  if (session_.GetInputCount() != 1 || session_.GetOutputCount() != 1) {
    throw std::runtime_error("Expected one ONNX input and one ONNX output");
  }
  Ort::AllocatorWithDefaultOptions allocator;
  const auto input = session_.GetInputNameAllocated(0, allocator);
  const auto output = session_.GetOutputNameAllocated(0, allocator);
  if (input_name_ != input.get() || output_name_ != output.get()) {
    throw std::runtime_error("Unexpected ONNX tensor names");
  }
  input_width_ = tensor_width(session_.GetInputTypeInfo(0));
  if (tensor_width(session_.GetOutputTypeInfo(0)) != joint_count) {
    throw std::runtime_error("ONNX action width must match G1 joint count");
  }
}

std::size_t OnnxRunner::input_width() const {
  return input_width_;
}

PolicyAction OnnxRunner::run(std::vector<float>& observations) {
  if (observations.size() != input_width_) {
    throw std::runtime_error("Incorrect ONNX observation width");
  }
  PolicyAction raw_action{};
  const std::array<std::int64_t, 2> in_shape{1, static_cast<std::int64_t>(input_width_)};
  const std::array<std::int64_t, 2> out_shape{1, static_cast<std::int64_t>(raw_action.size())};
  const auto input = Ort::Value::CreateTensor<float>(memory_, observations.data(),
      observations.size(), in_shape.data(), in_shape.size());
  auto output = Ort::Value::CreateTensor<float>(memory_, raw_action.data(), raw_action.size(),
      out_shape.data(), out_shape.size());
  const char* inputs[] = {input_name_.c_str()};
  const char* outputs[] = {output_name_.c_str()};
  session_.Run(Ort::RunOptions{nullptr}, inputs, &input, 1, outputs, &output, 1);
  if (!std::all_of(raw_action.begin(), raw_action.end(), [](float value) { return std::isfinite(value); })) {
    throw std::runtime_error("Non-finite ONNX action");
  }
  return raw_action;
}

}  // namespace g1
