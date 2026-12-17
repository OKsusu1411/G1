# G1 정책 빌더 이식 변경안

## 결론

AISL-MuJoCo의 관측·action·ONNX 실행 흐름을 G1에 이식합니다. `g1_control.cpp`가 YAML을 한 번 읽고 전체 설정을 관측 빌더, ONNX 실행기, PD 함수와 IO에 전달합니다. 정책 관절 그룹과 관측 크기는 실행 시 YAML과 ONNX 모델에서 읽습니다. 제어 스레드는 `control_frequency_hz: 500`으로 실행하고 `policy_decimation: 5`에 따라 다섯 제어 틱마다 한 번 추론합니다. ONNX Runtime은 `policy_checkpoint_path`에서 모델을 직접 엽니다.

## 로직

- 제어 틱은 2 ms이며 정책 스텝은 10 ms입니다. 연속으로 새 피드백을 받으면 첫 틱에서 추론한 action을 총 다섯 틱에 사용합니다. 매 틱의 현재 `q/dq`로 PD 토크를 다시 계산하고, 다섯 틱 뒤 새 관측으로 action을 갱신합니다. 이는 Isaac Lab에서 정책 action 하나를 여러 물리 스텝에 사용하는 방식과 같습니다. [Isaac Lab decimation 문서](https://isaac-sim.github.io/IsaacLab/main/source/api/lab/isaaclab.envs.html)
- `steady_clock`으로 제어 틱을 예약합니다. 추론이 있는 틱에서 ONNX도 같은 제어 스레드에서 실행되므로, 한 틱의 작업이 기한을 넘기면 다음 실행을 재예약합니다. 새 피드백이 없는 틱에는 토크를 다시 계산하거나 송신하지 않습니다. 마지막 유효 상태 이후 100 ms가 지나거나 유효하지 않은 관절 상태를 수신하면 이력·위상·보관 action을 초기화하고, 다음 유효 상태에서 추론부터 시작합니다.
- `joint_names` 개수와 중복을 검사하고, YAML의 두 `policy_joint_order` 목록이 모든 인덱스를 정확히 한 번씩 포함하는지 확인합니다. `arm`과 `leg`의 목록 길이는 YAML에서 계산합니다. `joint_names`는 IO가 사용하는 기존 G1 compact 순서로 작성해야 합니다. 예를 들어 인덱스 13인 `left_shoulder_pitch_joint`는 SDK 슬롯 15를 가리킵니다. ONNX의 전체 입력 너비는 에이전트 내부의 관절 순서까지 검증할 수 없으므로 기본 YAML 매핑은 MuJoCo 관측과 비교했습니다.
- 현재 YAML의 ONNX 관측은 `[arm 264 | leg 282]`입니다. 에이전트마다 현재 프레임 뒤에 `history_buffer_size`개(기본 5개)의 이전 프레임을 오래된 순서부터 붙입니다. 프레임에는 자이로, 몸체 좌표 중력, 고정 속도 명령, 위상 sin/cos, 기본 자세 대비 관절 위치, 관절 속도, 직전 raw action이 순서대로 들어갑니다. [MuJoCo 관측 빌더](../AISL-MuJoCo/ctrl/policy/obs_builder.cpp#L37)
- ONNX 출력 `[arm 11 | leg 12]`를 다음 관측용으로 그대로 보관합니다. 같은 관절 매핑으로 action을 기본 YAML 순서에 배치한 뒤 `make_pd_command(config, action, state)`가 `q_ref = action * action_scale + natural_joint_pos`와 토크를 계산합니다. PD 설정은 DDS를 시작하기 전에 검사하고, 호출마다 메모리의 전체 YAML에서 필요한 값으로 읽습니다. [MuJoCo action 변환](../AISL-MuJoCo/ctrl/controller.cpp#L13)
- 기본 체크포인트 경로는 저장소 루트에서 실행할 때의 상대 경로입니다. ONNX 실행기는 모델을 CPU에서 로드하고 입출력 수, 이름, float32 타입 및 텐서 형상을 검증한 뒤 0 입력으로 예열합니다. G1 체크포인트의 학습 관측과 action을 확인할 때까지 모터 명령 발행 설정은 기동 시 거부합니다. [MuJoCo ONNX 실행기](../AISL-MuJoCo/ctrl/policy/ort_runner.cpp#L21)

## 변경 코드

### `config/g1_23dof_cfg.yaml` 4–9행

500 Hz 제어와 5틱 간격 추론, 1초 위상, ONNX 텐서 이름 및 에이전트별 관절 인덱스를 설정합니다.

```yaml
history_buffer_size: 5
policy_checkpoint_path: checkpoint/agent_92000.onnx
policy_device: cpu
control_frequency_hz: 500
policy_decimation: 5
policy_input_name: observations
policy_output_name: actions
policy_phase_period_s: 1.0
policy_velocity_command: [0.0, 0.0, 0.0]
# Zero-based indices in joint_names. ONNX packs arm before leg.
policy_joint_order:
  arm: [12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22]
  leg: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]
action_scale: 0.5
publish_motor_commands: false
```

### `g1_control/lib/g1_23dof/yaml_handler.hpp` 1–26행

사용자가 분리한 YAML 읽기 기능을 재사용합니다. 기존 출력 인수 오버로드와 함께 값 반환 오버로드를 제공하며, 포함 가드와 예외 헤더를 명시합니다.

```cpp
#pragma once

#include <yaml-cpp/yaml.h>
#include <cstdio>
#include <stdexcept>
#include <string>

// Read setting parameters from YAML file
template<typename T>
void inline load_setting(T& buffer, const YAML::Node& config, const char* key) {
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
};

template<typename T>
T inline load_setting(const YAML::Node& config, const char* key) {
  T value{};
  load_setting(value, config, key);
  return value;
}

// Write setting into YAML file (on progress)
template<typename T>
void inline write_setting(T& buffer, const YAML::Node& config, const char* key) {
    // Maybe later haha
};
```

### `g1_control/lib/g1_23dof/pd_controller.hpp` 1–25행

중복된 매개변수 이름을 고치고, 전체 YAML·action·현재 상태를 받는 공개 PD 함수 하나를 선언합니다.

```cpp
#ifndef _PD_CONTROLLER_H
#define _PD_CONTROLLER_H

#include "io.hpp"
#include <yaml-cpp/yaml.h>


namespace g1 {

using PolicyAction = std::array<float, joint_count>;

unitree_hg::msg::dds_::LowCmd_ make_pd_command(const YAML::Node& config,
                                             const PolicyAction& action,
                                             const JointState& state);

}  // namespace g1

#endif  // _PD_CONTROLLER_H
```

### `g1_control/src/g1_23dof/pd_controller.cpp` 1–23행

고정 길이 배열로 PD 설정을 읽고 기준 위치와 토크를 계산합니다. 계산한 토크를 기존 SDK 모터 슬롯에 배치합니다.

```cpp
#include "pd_controller.hpp"
#include "yaml_handler.hpp"

#include <cmath>
#include <stdexcept>

unitree_hg::msg::dds_::LowCmd_ g1::make_pd_command(const YAML::Node& config,
                                                 const PolicyAction& action,
                                                 const JointState& state) {
  float action_scale{};
  std::array<float, joint_count> natural_joint_pos{};
  std::array<float, joint_count> joint_p_gain{};
  std::array<float, joint_count> joint_d_gain{};
  load_setting(action_scale, config, "action_scale");
  load_setting(natural_joint_pos, config, "natural_joint_pos");
  load_setting(joint_p_gain, config, "joint_p_gain");
  load_setting(joint_d_gain, config, "joint_d_gain");

  unitree_hg::msg::dds_::LowCmd_ command{};
  command.mode_pr() = 0;  // Pitch/roll joint coordinates.
  for (std::size_t joint = 0; joint < action.size(); ++joint) {
    const float q_ref = action[joint] * action_scale + natural_joint_pos[joint];
    const float torque = joint_p_gain[joint] * (q_ref - state.q[joint]) -
                         joint_d_gain[joint] * state.dq[joint];
    if (!std::isfinite(q_ref) || !std::isfinite(torque)) {
      throw std::runtime_error("Non-finite PD reference or torque");
    }
    auto& motor = command.motor_cmd()[joint_slots[joint]];
    motor.mode() = 1;
    motor.tau() = torque;
  }
  return command;
}
```

### `g1_control/lib/g1_23dof/io.hpp` 16행 앞과 71행 뒤

YAML 타입을 전방 선언하고 전체 YAML을 받는 IO 생성자를 추가합니다. logger가 호출하는 생성자도 유지합니다.

```cpp
namespace YAML {
class Node;
}

  explicit Io(const YAML::Node& config);
```

### `g1_control/src/g1_23dof/io.cpp` 2행 뒤와 39행 뒤

전체 YAML에서 네트워크와 발행 여부를 읽어 기존 생성자에 전달합니다.

```cpp
#include "yaml_handler.hpp"

g1::Io::Io(const YAML::Node& config)
    : Io(load_setting<std::string>(config, "network").c_str(),
         load_setting<bool>(config, "publish_motor_commands")) {}
```

### `g1_control/lib/g1_23dof/policy.hpp` 신규 파일 1행부터

실행 시 배열 크기를 정하는 관측 빌더와 ONNX 실행기 및 제어 주기 변환 함수의 인터페이스입니다.

```cpp
#ifndef G1_POLICY_HPP
#define G1_POLICY_HPP

#include "pd_controller.hpp"

#include <onnxruntime_cxx_api.h>

#include <array>
#include <chrono>
#include <string>
#include <vector>

namespace g1 {

struct ControlTiming {
  std::chrono::steady_clock::duration control_period;
  int policy_decimation;
  std::chrono::duration<double> policy_period;
};

ControlTiming load_control_timing(const YAML::Node& config);

class ObservationBuilder {
 public:
  ObservationBuilder(const YAML::Node& config, std::size_t model_input_width);
  void reset();
  std::vector<float>& step(const JointState& state, const std::array<float, 4>& quaternion,
                           const std::array<float, 3>& gyro);
  PolicyAction commit_action(const PolicyAction& raw_action);

 private:
  struct Agent {
    std::vector<std::size_t> joints;
    std::vector<float> history;
  };

  std::array<Agent, 2> agents_;
  std::array<float, joint_count> q_default_{};
  std::array<float, 3> velocity_command_{};
  int phase_steps_ = 0;
  int phase_step_ = 0;
  PolicyAction raw_previous_{};
  std::vector<float> observations_;
};

class OnnxRunner {
 public:
  explicit OnnxRunner(const YAML::Node& config);
  std::size_t input_width() const;
  PolicyAction run(std::vector<float>& observations);

 private:
  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "g1_policy"};
  Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  Ort::Session session_{nullptr};
  std::string input_name_;
  std::string output_name_;
  std::size_t input_width_ = 0;
};

}  // namespace g1

#endif  // G1_POLICY_HPP
```

### `g1_control/src/g1_23dof/policy.cpp` 신규 파일 1행부터

YAML의 관절 순서·이력·텐서 이름을 읽습니다. 두 에이전트의 프레임 너비와 이력을 계산한 뒤 ONNX 입력 너비에 맞는지 확인하고, 같은 관절 인덱스로 PD용 action을 재배치합니다.

```cpp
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

void ObservationBuilder::reset() {
  phase_step_ = 0;
  raw_previous_.fill(0.0F);
  for (auto& agent : agents_) {
    std::fill(agent.history.begin(), agent.history.end(), 0.0F);
  }
}

std::vector<float>& ObservationBuilder::step(const JointState& state,
    const std::array<float, 4>& quaternion, const std::array<float, 3>& gyro) {
  const auto gravity = projected_gravity(quaternion);
  const double angle = 2 * std::acos(-1.0) * phase_step_ / phase_steps_;
  const std::array<float, 11> common = {gyro[0], gyro[1], gyro[2], gravity[0], gravity[1],
      gravity[2], velocity_command_[0], velocity_command_[1], velocity_command_[2],
      static_cast<float>(std::sin(angle)), static_cast<float>(std::cos(angle))};

  auto output = observations_.begin();
  std::size_t raw_offset = 0;
  for (auto& agent : agents_) {
    const auto frame_start = output;
    output = std::copy(common.begin(), common.end(), output);
    const auto count = agent.joints.size();
    for (std::size_t i = 0; i < count; ++i) {
      const auto joint = agent.joints[i];
      output[i] = state.q[joint] - q_default_[joint];
      output[count + i] = state.dq[joint];
      output[2 * count + i] = raw_previous_[raw_offset + i];
    }
    raw_offset += count;
    output += 3 * count;
    const auto frame_end = output;
    if (!std::all_of(frame_start, frame_end, [](float value) { return std::isfinite(value); })) {
      throw std::runtime_error("Non-finite policy observation");
    }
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
```

### `g1_control/src/g1_control.cpp` 1–207행

전체 YAML을 각 구성 요소에 전달하고 기동 검사를 마친 뒤 제어 스레드를 시작합니다. 제어 틱과 추론 간격을 따로 관리하며 새 피드백마다 보관 action으로 PD를 다시 계산합니다.

```cpp
#include "io.hpp"
#include "policy.hpp"
#include "yaml_handler.hpp"

#include <chrono>
#include <cstdio>
#include <exception>
#include <future>
#include <optional>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {

const char default_config_path[] = "config/g1_23dof_cfg.yaml";
const bool checkpoint_matches_training = false;
using Clock = std::chrono::steady_clock;

struct ControlState {
  std::optional<g1::PolicyAction> held_action;
  int ticks_until_policy = 0;
  Clock::time_point last_feedback{};
};

void reset_control(ControlState& state, g1::ObservationBuilder& builder) {
  state = {};
  builder.reset();
}

void control_tick(const YAML::Node& config, g1::Io& io, g1::ObservationBuilder& builder,
                  g1::OnnxRunner& runner, ControlState& control, int decimation,
                  bool publish_motor_commands) {
  const bool fresh = io.update();
  const auto now = Clock::now();
  const std::chrono::milliseconds reset_gap(100);
  if (control.last_feedback != Clock::time_point{} && now - control.last_feedback >= reset_gap) {
    reset_control(control, builder);
  }
  if (control.ticks_until_policy > 0) {
    --control.ticks_until_policy;
  }
  if (!fresh) {
    return;
  }

  const auto* state = io.get_joint_state();
  if (state == nullptr) {
    reset_control(control, builder);
    return;
  }
  control.last_feedback = now;
  if (control.ticks_until_policy == 0) {
    auto& observations = builder.step(*state, io.get_quaternion(), io.get_gyroscope());
    control.held_action = builder.commit_action(runner.run(observations));
    control.ticks_until_policy = decimation;
  }
  const auto command = g1::make_pd_command(config, *control.held_action, *state);
  if (publish_motor_commands && !io.write_motor_command(command)) {
    throw std::runtime_error("Motor command was rejected or could not be published");
  }
}

void run_control(const YAML::Node& config, g1::Io& io, g1::ObservationBuilder& builder,
                 g1::OnnxRunner& runner, const g1::ControlTiming& timing,
                 bool publish_motor_commands) {
  ControlState state;
  auto deadline = Clock::now();
  while (true) {
    control_tick(config, io, builder, runner, state, timing.policy_decimation, publish_motor_commands);
    deadline += timing.control_period;
    const auto now = Clock::now();
    if (deadline <= now) {
      deadline = now + timing.control_period;
    }
    std::this_thread::sleep_until(deadline);
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 2) {
    std::fprintf(stderr, "Usage: %s [config.yaml]\n", argv[0]);
    return 2;
  }
  const char* config_path = argc == 2 ? argv[1] : default_config_path;
  try {
    const YAML::Node config = YAML::LoadFile(config_path);
    const bool publish_motor_commands = load_setting<bool>(config, "publish_motor_commands");
    if (publish_motor_commands && !checkpoint_matches_training) {
      throw std::runtime_error("Confirm this checkpoint against its training observation and action before publishing");
    }

    const auto timing = g1::load_control_timing(config);
    g1::OnnxRunner runner(config);
    g1::ObservationBuilder builder(config, runner.input_width());
    std::vector<float> warmup(runner.input_width());
    (void)runner.run(warmup);
    (void)g1::make_pd_command(config, g1::PolicyAction{}, g1::JointState{});

    g1::Io io(config);
    // This launch mode starts a control thread and propagates its exceptions through get().
    std::async(std::launch::async, [&] {
      run_control(config, io, builder, runner, timing, publish_motor_commands);
    }).get();
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s: %s\n", config_path, error.what());
    return 1;
  }
  return 0;
}
```

### `CMakeLists.txt` 52–55행

현재 PD 파일명과 이식한 정책 소스를 정책 타깃에 등록합니다.

```cmake
    add_executable(g1_policy
        g1_control/src/g1_control.cpp
        g1_control/src/g1_23dof/io.cpp
        g1_control/src/g1_23dof/pd_controller.cpp
        g1_control/src/g1_23dof/policy.cpp)
```

## 검증 결과와 범위

- 임시 디렉터리에서 `g1_control`과 `g1_policy`를 `-Wall -Wextra -Werror`로 빌드했습니다. 정책 실행이 활성 발행 설정을 DDS 초기화 전에 거부하는 것을 확인했습니다.
- 기본 설정에서 제어 주기 2 ms와 추론 주기 10 ms를 확인했습니다. 가짜 IO의 새 피드백 500틱 동안 100회 추론했으며, 보관 action과 매 틱의 최신 상태를 사용하는 PD 토크를 확인했습니다. 새 피드백 누락 및 무효 상태에서 송신을 건너뛰고, 이력이 초기화된 뒤 첫 유효 상태에서 추론부터 하는 것도 검증했습니다.
- 기본 관절 순서와 좌우 교차 순서에서 총 484스텝의 관측 546개 값이 같은 100 Hz 설정의 MuJoCo 기준 빌더와 일치했습니다. PD 토크와 SDK 슬롯을 확인했습니다. 이력 0을 사용하는 별도 관측 빌더 사례와 ONNX 입력 너비 불일치도 검사했습니다.
- ONNX Runtime 1.20.1 CPU에서 현재 모델의 예열과 추론을 확인했습니다. 없는 모델 경로, 잘못된 제어 주파수·decimation·위상·관절 그룹과 PD 설정을 거부했습니다.
- G1 모델에 사용한 실제 학습 주기와 학습 관측은 검증하지 않았습니다. 실기 연결과 실제 DDS 모터 명령 발행 없이 시험했습니다. 실제 배포 장비에서 500 Hz 제어의 스케줄 지터와 추론 시간을 측정하는 작업은 남아 있습니다.
