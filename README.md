# G1 Onboard Controller

Unitree G1 Edu+ 23-DoF에서 학습된 ONNX policy를 실행하기 위한 C++17 onboard controller입니다.

동일한 controller를 MuJoCo simulation과 실제 G1 hardware에서 사용할 수 있으며, 실제 로봇에서는 Jetson에서 실행합니다.

## Features

- ONNX Runtime 기반 RL policy inference
- 100 Hz low-level control loop
- Unitree wireless remote를 이용한 mode 전환 및 velocity command
- FixStand / RL / Passive control mode
- Unitree Motion Service 제어권 인수 및 정상 반환
- LowState 및 외부 LowCmd monitoring
- Simulation과 Hardware에서 동일한 controller code 사용

## Documentation

| 문서 | 내용 |
|---|---|
| [Build & Offline Validation](docs/build.md) | Dependency, Build, CTest, Timing Benchmark |
| [Hardware Deployment](docs/hardware.md) | 실제 G1 진단, 실행, 종료 및 제어권 반환 |
| [Policy Deployment](docs/policy.md) | ONNX policy 설정, observation/action, policy 교체 |
| [Architecture](docs/architecture.md) | Controller 구조, FSM, control loop, DDS 및 authority workflow |

처음 사용하는 경우 다음 순서로 진행합니다.

```text
Build & Offline Validation
          ↓
MuJoCo Simulation
          ↓
Hardware Diagnostics
          ↓
Hardware Deployment
```

---

## Quick Start

### 1. Build

필요한 dependency와 설치 방법은 [docs/build.md](docs/build.md)를 참고합니다.

```bash
cmake -S . -B build \
  -DUNITREE_SDK2_DIR=<SDK2 path> \
  -DONNXRUNTIME_ROOT=<ONNX Runtime path>

cmake --build build -j 4
(cd build && ctest --output-on-failure)
```

### 2. Simulation (MuJoCo Validation)

`config/g1_23dof.yaml`에서 다음 설정을 사용합니다.

```yaml
mode: sim
```

AISL-MuJoCo와 controller를 각각 실행해야하며, Simulation 실행 방법과 환경 설정은 [AISL-MuJoCo](https://github.com/DiligentYoon/AISL-MuJoCo)를 참고합니다.

```bash
# Terminal 1 — AISL-MuJoCo
./build/g1_sim --band on --gamepad

# Terminal 2 — G1 Controller
./build/g1_ctrl
```

### 3. Hardware

실제 G1에서는 먼저 읽기 전용 diagnostics를 실행합니다.

```bash
./build/g1_diagnostics eth0 5
```

이후 `config/g1_23dof.yaml`을 Hardware mode로 변경합니다.

```yaml
mode: hw
network_interface: "eth0"
```

Controller를 실행합니다.

```bash
./build/g1_ctrl
```

실제 로봇에서는 Motion Service 해제와 LowCmd 송신이 발생하므로 반드시 [docs/hardware.md](docs/hardware.md)의 전체 절차를 먼저 확인합니다.

---

## Controls

| Input | Function |
|---|---|
| `L2 + Up` | FixStand |
| `R1 + X` | RL |
| `Select` | 정상 종료 |
| Left Stick Y | Forward velocity |
| Right Stick X | Yaw velocity |
| `L2 + F1 + B` | Unitree 기본 Emergency Stop |

Controller는 시작 검사를 통과하면 자동으로 FixStand에 진입합니다.

FixStand는 현재 관절 자세에서 default pose까지 3초 동안 이동하며, RL은 FixStand에서 `R1 + X`로 전환합니다.

정상 종료 시 Select 또는 `Ctrl+C`를 사용합니다. Controller는 Passive damping을 거친 뒤 자체 LowCmd 송신을 종료하고 Hardware mode에서는 Unitree Motion Service에 제어권을 반환합니다.

---

## Configuration

Runtime 설정은 `config/g1_23dof.yaml`에서 관리합니다.

주요 설정:

```text
mode
network_interface
control_frequency_hz

default_joint_pos
joint_stiffness
joint_damping

policy_path
history_length
action_scale
gait_phase_period_s
vx_range
wz_range

arm_joint_order
leg_joint_order
```

Policy와 함께 학습된 parameter는 임의로 변경하지 않습니다.

자세한 내용은 [docs/policy.md](docs/policy.md)를 참고합니다.

---

## Safety

실제 로봇에서는 다음 원칙을 지킵니다.

- 최초 Hardware 실행은 로봇을 지지 장치에 고정한 상태에서 수행합니다.
- Controller 실행 전 `g1_diagnostics`로 LowState, motor, IMU, gamepad 및 Motion Service 상태를 확인합니다.
- 프로그램과 독립적인 물리적 정지 수단을 항상 사용할 수 있어야 합니다.
- Unitree 기본 Emergency Stop은 `L2 + F1 + B`를 사용합니다.
- 예상하지 못한 움직임이나 통신 이상이 발생하면 Hardware test를 중단하고 원인을 확인합니다.

상세한 Hardware 실행 및 복구 절차는 [docs/hardware.md](docs/hardware.md)를 따릅니다.

---

## Repository Structure

```text
config/             Runtime configuration
checkpoint/         ONNX policies (tracked; the deployed one is policy_path in the config)
include/g1_23dof/   Controller interfaces and shared types
src/g1_23dof/       Controller implementation
tools/              Diagnostics and deployment utilities
tests/              Offline and loopback tests
docs/               Build, hardware, policy and architecture documentation
```

Controller 내부 구조와 실행 workflow는 [docs/architecture.md](docs/architecture.md)를 참고합니다.
