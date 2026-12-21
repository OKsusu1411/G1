# G1 Onboard Controller Architecture

## 1. Overview

본 프로젝트는 Unitree G1 23-DoF에서 학습된 ONNX policy를 실제 로봇에서 실행하기 위한 코드 베이스이다.

전체 제어 경로는 다음과 같다.

```text
LowState
   ↓
StateReader
   ↓
Controller
   ↓
FSM ────────────────┐
   ↓                 │
FixStand / RL        │ Passive
   ↓                 │
Joint Target         │
   └───────┬─────────┘
           ↓
   CommandPublisher
           ↓
        LowCmd
           ↓
          G1
```

Hardware mode에서는 이 제어 경로와 별도로 Unitree Motion Service의 제어권을 인수·감시·반환한다.

---

## 2. Main Components

| Module | 역할 |
|---|---|
| `main.cpp` | 설정 및 ONNX 초기화, DDS network 선택, signal 처리, Controller 실행 및 종료 |
| `controller.cpp` | 시작 절차와 100 Hz control loop를 관리하고 각 module의 실행 순서를 조정 |
| `fsm.cpp` | Finite State Machine (FSM)을 의미하며, 현재 제어 Mode와 fault detection, 그에따른 reaction을 결정 |
| `io.hpp`, `io.cpp` | Robot 통신 interface. 수신: DDS network, `LowState` 수신·검증 및 최신 robot state 관리. 송신: `LowCmd` 생성·CRC 계산·송신, 외부 `LowCmd` 감지 |
| `gamepad.cpp` | Unitree remote 입력을 Mode 전환 및 velocity command로 변환 |
| `policy.cpp` | Observation 구성, history 관리, ONNX inference, action-to-target 변환 |
| `authority.cpp` | Hardware mode의 Motion Service 해제, 상태 감시 및 제어권 반환 |
| `config/g1_23dof.yaml` | Controller와 policy에 필요한 parameter 정의 |

소스는 `src/g1_23dof/`, 헤더는 `include/g1_23dof/`에 있으며 `#include "g1_23dof/<name>.hpp"`로 포함한다. 각 module의 compile-time constant는 해당 module의 헤더에 정의한다.

`io.cpp`(`StateReader`, `LowCmd` 생성·송신, 외부 `LowCmd` 감지)는 한 번만 compile되어 `g1_control`에만 포함된다. `LowState` CRC·검증·decoding, network 초기화, snapshot 갱신 규칙(`detail::add_valid`)은 `io.hpp`의 inline 함수이며, read-only `g1_diagnostics`는 이를 자체 subscriber와 함께 사용하고 `g1_base`(`gamepad.cpp`, `authority.cpp`)만 link한다. 따라서 `g1_diagnostics`는 `LowCmd` 송신 코드를 포함하지 않으며, `tests/test_no_sending_code.sh`가 `g1_diagnostics`와 `libg1_base.a`의 심볼을 검사한다.

---

## 3. Program Startup

`main.cpp`는 다음 순서로 프로그램을 초기화한다.

```text
Load YAML configuration
        ↓
Create ONNX Runtime session
        ↓
Create Controller
        ↓
Select DDS network
        ↓
Register exit signals
        ↓
Controller::start()
        ↓
Controller::run()
        ↓
Controller::return_control()
        ↓
Exit
```

### Simulation

Simulation mode는 DDS domain 1과 loopback interface(`lo`)를 사용한다.

### Hardware

Hardware mode는 DDS domain 0과 설정된 network interface(`eth0`)를 사용한다.

`Controller::start()`는 다음 순서로 동작한다.

1. `LowState` 및 `LowCmd` subscriber/publisher 초기화
2. 약 2초간 state 수신 및 시작 조건 확인
3. Hardware mode에서 Unitree Motion Service 해제
4. Motion Service monitor 시작
5. 다시 약 2초간 state와 제어권 상태 확인
6. 조건을 통과하면 `FixStand`로 시작

Motion Service 해제 전에는 Unitree 기본 controller가 `LowCmd`를 송신할 수 있으므로 외부 `LowCmd` 여부를 시작 거부 조건으로 사용하지 않는다.

해제 이후에는 Motion Service가 released 상태이고 외부 `LowCmd`가 일정 시간 동안 없어야 Controller가 시작된다.

---

## 4. Control Loop

`Controller::run()`은 설정된 100 Hz 주기로 `run_cycle()`을 반복한다.

한 control cycle은 다음 순서로 진행된다.

```text
1. Read latest LowState
        ↓
2. Build FsmInput
        ↓
3. FSM update
        ↓
4. Compute command
   ├─ Passive  → damping command
   ├─ FixStand → interpolated joint target
   └─ RL       → observation → ONNX → joint target
        ↓
5. Publish LowCmd
        ↓
6. Wait until next 10 ms cycle
```

제어 루프는 하나의 thread에서 순차적으로 실행된다. 놓친 cycle을 다시 몰아서 실행하지 않고, 현재 시점을 기준으로 다음 주기를 다시 설정한다.

RL 이외의 Mode에서는 policy history를 reset한다. RL에서 inference exception이 발생하면 FSM이 Passive로 전환되고 해당 cycle부터 damping command가 사용된다.

---

## 5. Finite-State Machine

Controller는 네 개의 Mode를 사용한다.

| Mode | 동작 |
|---|---|
| `Passive` | `kp = 0`, 고정 damping gain으로 관절 감쇠 |
| `FixStand` | 진입 시 관절각에서 default pose까지 3초 동안 선형 보간 후 유지 |
| `RL` | ONNX policy가 생성한 joint target을 학습 PD gain으로 tracking |
| `Terminated` | `LowCmd` 송신을 종료하고 control loop를 끝냄 |

기본 Mode flow는 다음과 같다.

```text
Start
  ↓
FixStand ───── R1 + X → RL
  ↑
  │
L2 + Up
  │
Passive

LowState / Policy fault
FixStand or RL → Passive

Exit request (Select)
Any Mode → Passive (2 s) → Terminated

Authority loss (외부 LowCmd감지)
Any Mode → Terminated
```

### Operator Requests

| 입력 | 기능 |
|---|---|
| `L2 + Up` | Passive → FixStand |
| `R1 + X` | FixStand → RL |
| `Select` | 정상 종료 요청 |
| Left Stick | Forward velocity command |
| Right Stick | Yaw velocity command |

Unitree 기본 Emergency Stop은 robot firmware의 기능을 사용하며 Controller 내부의 Mode 전환 입력으로 처리하지 않는다.

### FaultStatus

FSM은 fault에 대해 다음 Status를 사용한다.

| FaultStatus | 의미 | 동작|
|---|---|----|
| `None` | fault 없는 정상상태 | operator request 처리 | 
| `Stale` | `LowState`가 오래되거나 수신이 안된경우  | Passive로 전환 |
| `Exit` | exit request가 들어온 상태 | 2초간 Passive 후 정상 종료 |
| `Authority` | 외부 LowCmd 감지. 제어권 상실로 판단 | 즉시 Terminated |

특히, `Authority`는 정상적인 Mode 전환이 아니라 런타임도중 발생할 수 있는 다른 `LowCmd` publisher가 나타나거나 Motion Service의 released 상태가 유지되지 않는 경우에 대한 terminal fault 처리이다.

---

## 6. Robot State and Gamepad Input

`StateReader`는 Unitree `rt/lowstate`를 비동기로 수신한다.

유효한 message에서 다음 정보를 Controller에 제공한다.

- 23개 joint position / velocity
- pelvis IMU quaternion
- pelvis angular velocity
- wireless remote packet
- `mode_machine`
- 수신 시각 및 유효 message 간 최대 gap

LowState는 CRC와 주요 numeric field의 finite 여부를 확인한 뒤 사용한다.

---

## 7. Policy Pipeline

RL Mode에서는 다음 pipeline으로 policy를 실행한다.

```text
RobotState + VelocityCommand
          ↓
ObservationBuilder
          ↓
Observation [1, N]
          ↓
ONNX Runtime
          ↓
Action [1, 23]
          ↓
Action-to-Target
          ↓
Joint Target [23]
```

Observation은 Arm agent와 Leg agent의 frame을 순서대로 연결하며 각 frame은 다음 정보를 포함한다.

- base angular velocity
- projected gravity
- velocity command
- gait phase
- joint position relative to default pose
- joint velocity
- previous action
- history frames

현재 설정에서는 5-step history를 사용한다.

Policy output은 다음 식으로 joint target으로 변환된다.

```text
q_target = q_default + action_scale × action
```

Policy joint order는 `arm_joint_order`, `leg_joint_order`를 통해 robot joint order로 변환된다.

---

## 8. LowCmd Generation

`CommandPublisher`는 현재 Mode에 따라 두 종류의 command를 생성한다.

### Position Command

FixStand와 RL에서 사용한다.

```text
q  = target joint position
kp = configured stiffness
kd = configured damping
```

### Passive Command

Passive에서 사용한다.

```text
q  = 0
kp = 0
kd = passive damping
```

`mode_pr`은 PR ankle mode로 고정하고, `mode_machine`은 최신 유효 `LowState`에서 받은 값을 그대로 `LowCmd`에 사용한다.

`CommandPublisher`는 자신이 최근 전송한 message의 CRC를 기억하여 `rt/lowcmd`에서 관찰되는 다른 command를 외부 publisher의 command로 구분한다.

---

## 9. Authority Management

Hardware mode에서는 Unitree Motion Service와 onboard controller가 동시에 motor command를 관리하지 않도록 별도의 authority workflow를 사용한다.

### Take Control

```text
CheckMode
   ↓
ReleaseMode
   ↓
Check released state
   ↓
Confirm foreign LowCmd is absent
   ↓
Start controller
```

`release_motion_service()`는 기존 active mode를 기억하고 Motion Service가 실제로 released 상태가 되었는지 `CheckMode()`로 확인한다.

### Runtime Monitoring

`MotionServiceMonitor`는 별도 thread에서 주기적으로 `CheckMode()`를 수행한다.

FSM은 다음 상황을 authority loss로 판단한다.

- Controller 시작 이후 새로운 외부 `LowCmd`가 관찰됨
- Motion Service가 released 상태가 아님
- Motion Service released 상태를 유효한 시간 내 확인할 수 없음

Authority loss가 발생하면 Controller는 추가 command를 보내지 않고 `Terminated`로 전환한다.

### Return Control

정상 종료에서는 다음 순서로 제어권을 Unitree Motion Service에 반환한다.

```text
Passive damping for 2 s
        ↓
Stop own LowCmd
        ↓
Select previous Motion Service mode
        ↓
Request Unitree Damping
        ↓
Confirm damping state
```

Authority loss로 종료된 경우에는 자동으로 제어권 반환을 시도하지 않는다.

---

## 10. Thread and DDS Structure

Controller의 핵심 제어 계산은 Main Thread에서 수행한다.

| 실행 주체 | 역할 |
|---|---|
| Main Thread | FSM, policy inference, command 생성·송신, 100 Hz timing |
| LowState DDS Callback | State validation 및 최신 `StateSnapshot` 갱신 |
| LowCmd DDS Callback | 외부 `LowCmd` 감지 |
| Motion Service Monitor | Hardware mode에서 Motion Service 상태 조회 |

비동기 callback은 state와 authority 정보를 갱신하지만 motor command를 직접 생성하거나 송신하지 않는다.

따라서 실제 motor command의 생성 순서는 Main Thread의 control loop에서 일관되게 관리된다.

---

## 11. Configuration Boundary

`config/g1_23dof.yaml`은 다음 runtime 설정을 관리한다.

- simulation / hardware mode
- hardware network interface
- control frequency
- default joint position
- PD gains
- ONNX policy path
- policy history length
- action scale
- gait phase period
- velocity command range
- policy joint order

Policy와 함께 학습된 parameter는 deployment 단계에서 임의로 변경하지 않는다.

빌드 및 검증 절차는 [`build.md`](build.md), 실제 로봇 운용 절차는 [`hardware.md`](hardware.md), policy 설정과 교체 방법은 [`policy.md`](policy.md)를 따른다.
