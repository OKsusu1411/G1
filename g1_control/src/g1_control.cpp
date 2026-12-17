#include "io.hpp"
#include "pd_control.hpp"

#include <onnxruntime_cxx_api.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace {

constexpr char default_config_path[] = "config/g1_23dof_cfg.yaml";
constexpr char input_name[] = "observations";
constexpr char output_name[] = "actions";
constexpr std::size_t arm_observation_count = 264;
constexpr std::size_t leg_observation_count = 282;
constexpr std::size_t leg_joint_count = 12;
constexpr std::size_t arm_joint_count = g1::joint_count - leg_joint_count;
constexpr bool observation_layout_verified = false;
constexpr std::array<std::string_view, g1::joint_count> joint_names_in_slot_order = {
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
    "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_pitch_joint", "right_hip_roll_joint",
    "right_hip_yaw_joint", "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint",
};

using Observations = std::array<float, arm_observation_count + leg_observation_count>;

struct ControlConfig {
  std::string network;
  std::string checkpoint_path;
  std::chrono::milliseconds period{};
  bool publish_motor_commands = false;
  g1::PdConfig pd;
};

template<typename T>
void load_setting(T& buffer, const YAML::Node& config, const char* key) {
  const YAML::Node node = config[key];
  const bool missing = !node.IsDefined() || node.IsNull();
  const bool blank = !missing && node.IsScalar() &&
                     node.Scalar().find_first_not_of(" \t\r\n") == std::string::npos;
  if (missing || blank) {
    throw std::runtime_error(std::string("Expected a non-empty value for ") + key);
  }
  try {
    buffer = node.as<T>();
  } catch (const YAML::BadConversion& error) {
    throw std::runtime_error(std::string("Invalid value for ") + key + ": " + error.what());
  }
}

void load_joint_values(std::array<float, g1::joint_count>& target,
                       const YAML::Node& yaml, const char* key) {
  std::vector<float> values;
  load_setting(values, yaml, key);
  if (values.size() != target.size() ||
      !std::all_of(values.begin(), values.end(), [](float value) { return std::isfinite(value); })) {
    throw std::runtime_error(std::string("Expected 23 finite joint values for ") + key);
  }
  std::copy(values.begin(), values.end(), target.begin());
}

ControlConfig load_config(const char* path) {
  const YAML::Node yaml = YAML::LoadFile(path);
  ControlConfig config;
  std::string device;
  int period_ms = 0;
  std::vector<std::string> joint_names;
  load_setting(config.network, yaml, "network");
  load_setting(config.checkpoint_path, yaml, "policy_checkpoint_path");
  load_setting(device, yaml, "policy_device");
  load_setting(period_ms, yaml, "policy_period_ms");
  load_setting(config.publish_motor_commands, yaml, "publish_motor_commands");
  load_setting(joint_names, yaml, "joint_names");
  load_setting(config.pd.action_scale, yaml, "action_scale");
  load_joint_values(config.pd.natural_joint_pos, yaml, "natural_joint_pos");
  load_joint_values(config.pd.joint_p_gain, yaml, "joint_p_gain");
  load_joint_values(config.pd.joint_d_gain, yaml, "joint_d_gain");

  if (!std::equal(joint_names.begin(), joint_names.end(),
                  joint_names_in_slot_order.begin(), joint_names_in_slot_order.end())) {
    throw std::runtime_error("YAML joint_names must match G1 23DOF joint order");
  }
  if (device != "cpu" || period_ms <= 0 || !std::isfinite(config.pd.action_scale)) {
    throw std::runtime_error("Expected CPU policy, positive period and finite action scale");
  }
  if (config.publish_motor_commands && !observation_layout_verified) {
    throw std::runtime_error("Policy observation layout must be verified before publishing");
  }
  config.period = std::chrono::milliseconds(period_ms);
  return config;
}

void check_tensor(const Ort::ConstTensorTypeAndShapeInfo& info, std::size_t width) {
  const auto dims = info.GetShape();
  if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || dims.size() != 2 ||
      (dims[0] != -1 && dims[0] != 1) || dims[1] != static_cast<std::int64_t>(width)) {
    throw std::runtime_error("Unexpected ONNX tensor type or shape");
  }
}

void check_model(const Ort::Session& session) {
  if (session.GetInputCount() != 1 || session.GetOutputCount() != 1) {
    throw std::runtime_error("Expected one ONNX input and one ONNX output");
  }
  Ort::AllocatorWithDefaultOptions allocator;
  const auto input = session.GetInputNameAllocated(0, allocator);
  const auto output = session.GetOutputNameAllocated(0, allocator);
  if (std::string_view(input.get()) != input_name || std::string_view(output.get()) != output_name) {
    throw std::runtime_error("Expected ONNX tensors named observations and actions");
  }
  check_tensor(session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo(), Observations{}.size());
  check_tensor(session.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo(), g1::joint_count);
}

Observations make_observations(const g1::Io& io, const g1::JointState& state) {
  Observations observations{};
  // Temporary layout. The model splits the arm block from the leg block.
  auto arm = std::copy_n(state.q.begin() + leg_joint_count, arm_joint_count, observations.begin());
  std::copy_n(state.dq.begin() + leg_joint_count, arm_joint_count, arm);

  auto leg = std::copy_n(state.q.begin(), leg_joint_count, observations.begin() + arm_observation_count);
  leg = std::copy_n(state.dq.begin(), leg_joint_count, leg);
  const auto& gyro = io.get_gyroscope();
  leg = std::copy(gyro.begin(), gyro.end(), leg);
  const auto& gamepad = io.get_gamepad();
  *leg++ = gamepad.lx;
  *leg++ = gamepad.ly;
  *leg = gamepad.rx;
  if (!std::all_of(observations.begin(), observations.end(), [](float value) { return std::isfinite(value); })) {
    throw std::runtime_error("Non-finite policy observation");
  }
  return observations;
}

g1::PolicyAction run_policy(Ort::Session& session, Observations& observations) {
  const std::array<std::int64_t, 2> shape{1, static_cast<std::int64_t>(observations.size())};
  const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  const auto input = Ort::Value::CreateTensor<float>(
      memory, observations.data(), observations.size(), shape.data(), shape.size());
  const char* inputs[] = {input_name};
  const char* outputs[] = {output_name};
  const auto result = session.Run(Ort::RunOptions{nullptr}, inputs, &input, 1, outputs, 1);
  const auto output_info = result.front().GetTensorTypeAndShapeInfo();
  if (output_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
      output_info.GetShape() != std::vector<std::int64_t>{1, static_cast<std::int64_t>(g1::joint_count)}) {
    throw std::runtime_error("Expected a float32 action tensor with shape [1, 23]");
  }
  g1::PolicyAction action{};
  const float* model_action = result.front().GetTensorData<float>();
  // The model emits arm then leg, while YAML lists leg then arm.
  std::rotate_copy(model_action, model_action + arm_joint_count,
                   model_action + action.size(), action.begin());
  return action;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 2) {
    std::fprintf(stderr, "Usage: %s [config.yaml]\n", argv[0]);
    return 2;
  }
  const char* config_path = argc == 2 ? argv[1] : default_config_path;
  try {
    const ControlConfig config = load_config(config_path);
    const Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "g1_policy");
    const Ort::SessionOptions options;
    Ort::Session session(env, config.checkpoint_path.c_str(), options);
    check_model(session);

    g1::Io io(config.network.c_str(), config.publish_motor_commands);
    while (true) {
      const auto next_step = std::chrono::steady_clock::now() + config.period;
      if (io.update()) {
        const auto* state = io.get_joint_state();
        if (state != nullptr) {
          auto observations = make_observations(io, *state);
          const auto action = run_policy(session, observations);
          const auto command = g1::make_pd_command(config.pd, action, *state);
          if (config.publish_motor_commands && !io.write_motor_command(command)) {
            throw std::runtime_error("Motor command was rejected or could not be published");
          }
        }
      }
      std::this_thread::sleep_until(next_step);
    }
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s: %s\n", config_path, error.what());
    return 1;
  }
}
