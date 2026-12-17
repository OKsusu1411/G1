#include "policy.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include "sha256.hpp"

namespace g1 {
namespace {

constexpr const char* kInputName = "observations";
constexpr const char* kOutputName = "actions";
constexpr double kHipPitchEffort = 139;  // [N m] machine type 10; type 4 has the weaker hip pitch gear with 88

// One agent: current frame and history, each with 11 common entries and q, dq, previous action of its joints.
int observation_size(const Config& config, const std::vector<int>& joints) {
  return (1 + config.history_length) * (11 + 3 * static_cast<int>(joints.size()));
}
int observation_size(const Config& config) {
  return observation_size(config, config.arm_joint_order) + observation_size(config, config.leg_joint_order);
}

}  // namespace

// ---------------------------------------------------------------------------------------------- ObservationBuilder

ObservationBuilder::ObservationBuilder(const Config& config)
    : q_default_(config.default_joint_pos), history_frames_(static_cast<std::size_t>(config.history_length)) {
  agents_[0].joints = config.arm_joint_order;
  agents_[1].joints = config.leg_joint_order;
  agents_[1].first_action = agents_[0].joints.size();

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

// ---------------------------------------------------------------------------------------- comparison with the training

std::vector<std::string> differences_from_training(const Config& config, const YAML::Node& training) {
  std::vector<std::string> found;
  const auto compare = [&](const std::string& name, const auto& ours, const auto& trained) {
    if (!(ours == trained)) found.push_back(name);
  };
  const auto names = [](const std::vector<int>& joints) {
    std::vector<std::string> list;
    for (int joint : joints) list.push_back(kJointNames[joint]);
    return list;
  };
  const auto list = [](const YAML::Node& node) { return node.as<std::vector<std::string>>(); };
  const auto range = [](const YAML::Node& node) {
    const auto values = node.as<std::vector<double>>();
    if (values.size() != 2) throw std::runtime_error("training export: a range does not have 2 entries");
    return std::array<double, 2>{values[0], values[1]};
  };
  try {
    compare("control_frequency_hz", 1 / config.control_frequency_hz, training["timing"]["step_dt"].as<double>());
    compare("arm_joint_order", names(config.arm_joint_order), list(training["joints"]["arm_names"]));
    compare("leg_joint_order", names(config.leg_joint_order), list(training["joints"]["leg_names"]));

    const YAML::Node actuator = training["actuator"];  // arrays in the joint order of the training environment
    const auto order = list(training["joints"]["articulation_names"]);
    for (int i = 0; i < kJoints; ++i) {
      const std::string joint = kJointNames[i];
      const auto k = static_cast<std::size_t>(std::find(order.begin(), order.end(), joint) - order.begin());
      if (order.size() != kJointNames.size() || k == order.size()) {
        throw std::runtime_error("training export: the joints are not those of this robot");
      }
      compare("default_joint_pos of " + joint, config.default_joint_pos[i], actuator["default_joint_pos"][k].as<float>());
      compare("joint_stiffness of " + joint, config.joint_stiffness[i], actuator["stiffness"][k].as<float>());
      compare("joint_damping of " + joint, config.joint_damping[i], actuator["damping"][k].as<float>());
      const auto limits = range(actuator["pos_limits"][k]);
      const bool finite = std::isfinite(limits[0]) && std::isfinite(limits[1]);
      if (!(finite && config.default_joint_pos[i] >= limits[0] && config.default_joint_pos[i] <= limits[1])) {
        found.push_back("default_joint_pos of " + joint + " is outside the position limits of the training");
      }
      if (joint == "left_hip_pitch_joint" || joint == "right_hip_pitch_joint") {
        compare("machine type (effort limit of " + joint + ")", kHipPitchEffort, actuator["effort_limit"][k].as<double>());
      }
    }

    const YAML::Node policy = training["policy_cfg"];
    compare("observation size, arm", observation_size(config, config.arm_joint_order), policy["observation_space"]["arm"].as<int>());
    compare("observation size, leg", observation_size(config, config.leg_joint_order), policy["observation_space"]["leg"].as<int>());
    compare("history_length", config.history_length, policy["history_length"].as<int>());
    compare("action_scale, arm", config.action_scale, policy["action_scale_factor"]["arm"].as<double>());
    compare("action_scale, leg", config.action_scale, policy["action_scale_factor"]["leg"].as<double>());
    compare("gait_phase_period_s", config.gait_phase_period_s, 2 * policy["time_period"].as<double>());
    compare("vx_range", config.vx_range, range(policy["command_ranges"]["lin_vel_x"]));
    compare("vy_range", config.vy_range, range(policy["command_ranges"]["lin_vel_y"]));
    compare("wz_range", config.wz_range, range(policy["command_ranges"]["ang_vel_z"]));
  } catch (const YAML::Exception& error) {
    throw std::runtime_error("training export " + config.training_export_path + " cannot be used: " + error.what());
  }
  return found;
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

OnnxRunner::OnnxRunner(const Config& config, const YAML::Node& training)
    : observation_size_(observation_size(config)) {
  // The hash is taken from the same bytes that are loaded, so the file cannot change in between.
  std::ifstream file(config.policy_path, std::ios::binary);
  if (!file) throw std::runtime_error("onnx: cannot read " + config.policy_path);
  const std::string bytes(std::istreambuf_iterator<char>(file), {});
  file_hash_ = sha256(bytes);
  const auto trained = load_setting<std::string>(training["onnx"], "sha256");
  if (file_hash_ != trained) {
    throw std::runtime_error("onnx: sha256 of " + config.policy_path + " is " + file_hash_ + ", in the training export " + trained);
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
  if (session_.GetInputNameAllocated(0, allocator).get() != std::string(kInputName)) throw std::runtime_error("onnx: input name");
  if (session_.GetOutputNameAllocated(0, allocator).get() != std::string(kOutputName)) throw std::runtime_error("onnx: output name");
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
  session_.Run(Ort::RunOptions{nullptr}, &kInputName, &input, 1, &kOutputName, &output, 1);
  return action;
}

// ---------------------------------------------------------------------------------------------------------- Policy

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
