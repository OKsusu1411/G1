# G1 23DOF 정책 제어 변경안

## 결론

`g1_control/src/g1_control.cpp`에 YAML → DDS 상태 수신 → ONNX 추론 → PD → DDS 명령 흐름을 추가합니다. `pd_control.hpp`와 `pd_control.cpp`에는 PD 공개 함수 하나를 둡니다. 기존 로거의 `g1_control` 타깃과 명령행을 보존하고, 새 소스는 `g1_policy` 타깃에서 빌드합니다. 현재 변경안은 검토용입니다.

## 로직

- `agent_92000.onnx`의 IR은 8, opset은 17입니다. `float32 observations[batch,546]` 한 개를 입력받아 그래프 내부에서 정규화한 뒤 `arm` 264개와 `leg` 282개로 분할합니다. 공유 네트워크를 거쳐 `arm` 11개, `leg` 12개를 이 순서로 이어 `float32 actions[batch,23]` 한 개를 반환합니다. 따라서 한 번만 추론하고, 입력은 `[arm 관측 264개 | leg 관측 282개]`로 채웁니다. [ONNX 파일](agent_92000.onnx)
- 사용자가 제공한 학습 `find_joints()` 정규식을 현재 YAML에 적용했습니다. Isaac Lab의 기본 `preserve_order=False`는 매칭된 관절을 입력 목록 순서대로 반환합니다. `right_hip_roll_join`을 `right_hip_roll_joint`로 교정하면 `arm`은 YAML 인덱스 `12–22`(허리·팔), `leg`는 `0–11`(다리)입니다. ONNX `Concat`은 `[arm 11 | leg 12]`를 출력하므로 PD 전에 `[leg 12 | arm 11]`로 재배치합니다. Claude가 매핑을 검토했고, 그룹 내부 순서는 사용자가 지정한 학습·YAML 관절 순서 일치를 전제로 합니다. 시작 시 YAML 관절명 순서와 IO의 고정 매핑이 일치하는지 검사합니다. [관절 설정](config/g1_23dof_cfg.yaml#L11) · [Isaac Lab `find_joints()`](https://isaac-sim.github.io/IsaacLab/v2.2.0/source/api/lab/isaaclab.assets.html)
- 임시 관측 순서는 `arm`에 허리와 팔의 `q`, `dq`, `leg`에 양쪽 다리의 `q`, `dq`, 골반 자이로와 게임패드 축을 넣고 각 블록의 나머지는 0으로 채웁니다. `make_observations()`만 교체하면 학습 관측 순서와 이력을 적용할 수 있습니다. 현재 `history_buffer_size: 5`는 학습 입력 구조가 확인된 뒤 연결합니다.
- `make_pd_command(config, action, state)`는 PD 설정 전체, YAML 순서의 23개 action 전체, 실측 `q/dq`를 인수로 받습니다. 관절마다 `q_ref = action × action_scale + natural_joint_pos`, `tau = kp × (q_ref − q) − kd × dq`를 계산합니다. 목표 속도는 0입니다. `LowCmd`의 활성 슬롯에는 `mode=1`과 계산한 `tau`를 넣고, 펌웨어의 PD 항에 해당하는 `kp/kd`는 0으로 둡니다.
- `write_motor_command()`는 명령을 계산한 `LowState` 스냅샷의 `mode_machine`을 헤더에 씁니다. 기존에 송신을 지원하던 G1 23DOF 기종 `10`과 현재 관측한 기종 `4`를 허용합니다. 스냅샷이 100 ms 이상 지났거나 최신 수신 기종·발목 표현이 바뀌면 발행을 거부합니다. 정책 루프는 현재 `get_joint_state()`가 제공하는 기종 `4`의 PR 피드백을 사용합니다. [현재 IO](g1_control/src/g1_23dof/io.cpp#L112)
- `action_scale`은 YAML에서 읽는 단일 스칼라입니다. 실제 학습 값이 현재 YAML에 없어 `null`로 표시합니다. `policy_period_ms: 20`은 임시 검사 주기이며 학습 주기는 별도 확인이 필요합니다. 관측 순서가 임시인 동안에는 수신, 추론, PD 패킷 생성까지 실행합니다. 발행 설정을 켜면 DDS 초기화 전에 오류를 반환합니다.

## 변경 코드

### `g1_control/lib/g1_23dof/io.hpp` 18행과 100행

기존 `joint_count` 선언 다음에 공통 관절 매핑을 둡니다. `lowstate_` 선언 다음에는 해당 프레임의 로컬 수신 시각을 저장합니다. `write_motor_command()` 선언 위의 설명을 `// Publish a command using the feedback consumed by update() on this thread.`로 교체합니다. [상수와 스냅샷 선언](g1_control/lib/g1_23dof/io.hpp#L18)

```cpp
// Map compact PR joint indices to Unitree SDK motor slots.
inline constexpr std::array<std::size_t, joint_count> joint_slots = {
    0, 1, 2, 3, 4, 5,
    6, 7, 8, 9, 10, 11,
    12,
    15, 16, 17, 18, 19,
    22, 23, 24, 25, 26,
};
```

```cpp
  std::chrono::steady_clock::time_point lowstate_received_{};
```

### `g1_control/src/g1_23dof/io.cpp` 12행, 18–26행, 82행, 120–122행, 221–269행

12행의 `command_mode_machine` 상수를 아래 선언으로 교체하고, 18–26행의 매핑은 헤더로 이동합니다. `update()`에서는 82행의 `lowstate_ = latest_lowstate_;` 다음에 수신 시각도 복사합니다. 120–122행의 관절 매핑 접근은 공통 매핑을 사용합니다. [상수](g1_control/src/g1_23dof/io.cpp#L12) · [스냅샷](g1_control/src/g1_23dof/io.cpp#L82) · [관절 변환](g1_control/src/g1_23dof/io.cpp#L120)

```cpp
constexpr std::uint8_t mode_machine_23dof_mode10 = 10;
```

```cpp
    lowstate_received_ = latest_lowstate_received_;
```

```cpp
  for (std::size_t joint = 0; joint < g1::joint_slots.size(); ++joint) {
    const std::size_t slot = g1::joint_slots[joint];
```

`write_motor_command()`를 아래 전체 함수로 교체합니다. 활성 슬롯 판정은 공통 매핑을 사용하므로 `<algorithm>`을 `#include <cmath>` 앞에 추가합니다. [명령 발행 함수](g1_control/src/g1_23dof/io.cpp#L221)

```cpp
// Publish a command tagged with the feedback used to compute it.
bool g1::Io::write_motor_command(const unitree_hg::msg::dds_::LowCmd_& command) {
  const auto mode_machine = lowstate_.mode_machine();
  if (!motor_commands_enabled_ || command.mode_pr() > 1 ||
      (mode_machine != mode_machine_23dof_rev1 && mode_machine != mode_machine_23dof_mode10)) {
    return false;
  }

  unitree_hg::msg::dds_::LowCmd_ packet{};
  packet.mode_machine() = mode_machine;
  packet.mode_pr() = command.mode_pr();
  for (std::size_t index = 0; index < g1::motor_slots; ++index) {
    const auto& input = command.motor_cmd()[index];
    if (input.mode() == 0) {
      continue;
    }
    const auto slot = std::find(g1::joint_slots.begin(), g1::joint_slots.end(), index);
    if (slot == g1::joint_slots.end() || input.mode() != 1 ||
        !std::isfinite(input.q()) || !std::isfinite(input.dq()) || !std::isfinite(input.tau()) ||
        !std::isfinite(input.kp()) || !std::isfinite(input.kd())) {
      return false;
    }

    auto& motor = packet.motor_cmd()[index];
    motor.mode() = input.mode();
    motor.q() = input.q();
    motor.dq() = input.dq();
    motor.tau() = input.tau();
    motor.kp() = input.kp();
    motor.kd() = input.kd();
  }

  static_assert(sizeof(packet) % sizeof(std::uint32_t) == 0, "Expected word-aligned LowCmd");
  std::array<std::uint32_t, sizeof(packet) / sizeof(std::uint32_t) - 1> words{};
  std::memcpy(words.data(), &packet, sizeof(packet) - sizeof(packet.crc()));
  packet.crc() = ::crc32_core(words.data(), static_cast<std::uint32_t>(words.size()));

  {
    std::lock_guard<std::mutex> lock(receive_mutex_);
    if (std::chrono::steady_clock::now() - lowstate_received_ >= max_command_state_age ||
        latest_lowstate_.mode_machine() != mode_machine ||
        latest_lowstate_.mode_pr() != lowstate_.mode_pr()) {
      return false;
    }
  }
  return lowcmd_publisher_.Write(packet);
}
```

### `g1_control/lib/g1_23dof/pd_control.hpp` 신규 파일 1행부터

정책 action과 관절 설정을 고정 길이 배열로 전달합니다. 공개 함수는 `make_pd_command()` 하나입니다.

```cpp
#ifndef G1_PD_CONTROL_HPP
#define G1_PD_CONTROL_HPP

#include "io.hpp"

namespace g1 {

using PolicyAction = std::array<float, joint_count>;

struct PdConfig {
  float action_scale = 0.0F;
  std::array<float, joint_count> natural_joint_pos{};
  std::array<float, joint_count> joint_p_gain{};
  std::array<float, joint_count> joint_d_gain{};
};

unitree_hg::msg::dds_::LowCmd_ make_pd_command(const PdConfig& config,
                                              const PolicyAction& action,
                                              const JointState& state);

}  // namespace g1

#endif  // G1_PD_CONTROL_HPP
```

### `g1_control/src/g1_23dof/pd_control.cpp` 신규 파일 1행부터

YAML 순서로 연산하고, 각 결과를 공통 매핑의 SDK 슬롯에 씁니다. 명령 상단의 `mode_machine`과 CRC는 IO가 설정합니다.

```cpp
#include "pd_control.hpp"

#include <cmath>
#include <stdexcept>

unitree_hg::msg::dds_::LowCmd_ g1::make_pd_command(const PdConfig& config,
                                                  const PolicyAction& action,
                                                  const JointState& state) {
  unitree_hg::msg::dds_::LowCmd_ command{};
  command.mode_pr() = 0;  // Pitch/roll joint coordinates.
  for (std::size_t joint = 0; joint < action.size(); ++joint) {
    const float q_ref = action[joint] * config.action_scale + config.natural_joint_pos[joint];
    const float torque = config.joint_p_gain[joint] * (q_ref - state.q[joint]) -
                         config.joint_d_gain[joint] * state.dq[joint];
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

### `g1_control/src/g1_control.cpp` 신규 파일 1행부터

YAML 읽기는 [`logger.cpp`의 `load_setting()`](g1_control/src/logger.cpp#L38)과 동일한 방식으로 처리합니다. 관절 이름은 고정 매핑 순서를, 세 관절 설정 배열은 길이와 유한성을 검사합니다. ONNX 텐서 이름과 입출력 차원을 확인하고, action 23개를 YAML 순서로 재배치해 PD에 전달합니다.

```cpp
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
```

### `config/g1_23dof_cfg.yaml` 4–8행과 20행

체크포인트 경로와 정책 설정을 추가합니다. 경로는 실행 디렉터리 기준입니다. 로거와 공유하는 `log_csv_path` 설정은 계속 사용됩니다. [설정 상단](config/g1_23dof_cfg.yaml#L4)

```yaml
history_buffer_size: 5
policy_checkpoint_path: agent_92000.onnx
policy_device: cpu
policy_period_ms: 20
action_scale: null  # Replace with the training action scale.
publish_motor_commands: false
log_csv_path: g1_log.csv
network: lo               # lo: 127.0.0.1,
```

20행의 `right_hip_roll_join`은 SDK 슬롯 순서 검증에 사용하는 실제 관절명으로 교정합니다. YAML 배열 인덱스는 그대로입니다. [관절 이름](config/g1_23dof_cfg.yaml#L20)

```yaml
- right_hip_roll_joint
```

### `CMakeLists.txt` 24–31행과 37행 다음

24–31행의 yaml-cpp 선택을 아래 내용으로 바꾸고, 마지막 Linux 링크 옵션 블록 뒤에 정책 타깃을 추가합니다. 기존 로거 빌드는 그대로 실행됩니다. 정책 빌드는 기존에 준비된 CPU ONNX Runtime의 경로를 `-DBUILD_G1_POLICY=ON -DONNXRUNTIME_ROOT=/path/to/onnxruntime`으로 지정합니다. [CMakeLists.txt](CMakeLists.txt#L24) · [ONNX Runtime C++ API](https://onnxruntime.ai/docs/api/c/struct_ort_1_1_session.html)

```cmake
if(TARGET yaml-cpp::yaml-cpp)
    set(G1_YAML_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
    set(G1_YAML_TARGET yaml-cpp)
else()
    message(FATAL_ERROR "yaml-cpp package did not export a CMake target")
endif()
target_link_libraries(g1_control PRIVATE unitree_sdk2 ${G1_YAML_TARGET})
```

```cmake
option(BUILD_G1_POLICY "Build the ONNX Runtime policy controller" OFF)
if(BUILD_G1_POLICY)
    set(ONNXRUNTIME_ROOT "" CACHE PATH "Path to an ONNX Runtime CPU distribution")
    find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
        HINTS "${ONNXRUNTIME_ROOT}"
        PATH_SUFFIXES include include/onnxruntime/core/session)
    find_library(ONNXRUNTIME_LIBRARY onnxruntime
        HINTS "${ONNXRUNTIME_ROOT}"
        PATH_SUFFIXES lib lib64)
    if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
        message(FATAL_ERROR "Set ONNXRUNTIME_ROOT to an ONNX Runtime CPU distribution")
    endif()

    add_executable(g1_policy
        g1_control/src/g1_control.cpp
        g1_control/src/g1_23dof/io.cpp
        g1_control/src/g1_23dof/pd_control.cpp)
    target_include_directories(g1_policy PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/g1_control/lib/g1_23dof"
        "${ONNXRUNTIME_INCLUDE_DIR}")
    target_compile_features(g1_policy PRIVATE cxx_std_17)
    set_target_properties(g1_policy PROPERTIES CXX_EXTENSIONS OFF)
    target_link_libraries(g1_policy PRIVATE unitree_sdk2 ${G1_YAML_TARGET} "${ONNXRUNTIME_LIBRARY}")
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_link_options(g1_policy PRIVATE "LINKER:--disable-new-dtags")
    endif()
endif()
```

## 검증 상태

- 모델 파일에서 입출력의 이름, 형상, 입력 블록 크기와 출력 헤드 크기를 직접 읽었습니다. 로컬 Isaac Lab의 `resolve_matching_names()`로 현재 YAML과 오타를 교정한 YAML의 매칭을 비교했습니다. 학습 관측 순서, 실제 action scale과 제어 주기는 확인이 필요합니다.
- 문서의 IO, PD, 정책 C++ 코드에 `-Wall -Wextra -Werror` 문법 검사를 실행했습니다. 정책 소스는 ONNX Runtime 1.20.1, Unitree SDK2, yaml-cpp 헤더로 검사했습니다. 인덱스가 구별되는 23개 입력으로 action 재배치, PD 토크와 활성·비활성 SDK 슬롯 35개, 비유한 action 거부를 실행 검증했습니다.
- 반영 뒤에는 ONNX Runtime으로 `[1,546] → [1,23]`을 실행하고, 알려진 `q/dq/action` 입력에서 23개 SDK 슬롯의 토크를 확인합니다. 모의 DDS에서 기종 `4`와 `10` 복사, 발목 좌표계 변경 및 오래된 스냅샷 거부를 확인합니다.
