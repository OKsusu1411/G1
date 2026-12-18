# Policy Deployment

## 1. ONNX Policy

Policy 파일은 `checkpoint/`에 저장하고, `config/g1_23dof.yaml`의 `policy_path`에 지정한다. 경로는 YAML 파일의 위치를 기준으로 한다.

```yaml
policy_path: ../checkpoint/<your/onnx/filename>
```

제어기는 ONNX Runtime CPU를 사용하여 `control_frequency_hz`(100 Hz)마다 추론한다.

| Tensor | Name | Shape | Type |
| --- | --- | --- | --- |
| Input | observations | [1, N] | float32 |
| Output | actions | [1, 23] | float32 |

## 2. Policy Configuration

`config/g1_23dof.yaml`의 다음 항목을 학습 환경과 일치시킨다.

| 항목 | 의미 |
| --- | --- |
| `control_frequency_hz` | Policy 및 Control 주기(학습 주기 100 Hz) |
| `default_joint_pos` | 기본 관절 자세 [rad] |
| `joint_stiffness`, `joint_damping` | Motor-side PD gain |
| `history_length` | 현재 Observation을 제외한 과거 Frame 수 |
| `action_scale` | Action의 관절 목표각 변환 배율 |
| `gait_phase_period_s` | 보행 위상 주기 [s] |
| `vx_range`, `wz_range` | 전진 속도 [m/s] 및 회전 속도 [rad/s] 명령 범위 |
| `arm_joint_order`, `leg_joint_order` | 학습 Policy의 관절 순서 |

기본 자세 및 PD gain의 배열 순서는 `include/types.hpp`의 `kJointNames`를 따른다. Policy 관절 순서는 이 배열과 독립적으로 지정하며, Arm 11개와 Leg 12개에 모든 관절을 중복 없이 포함한다.

> 프로그램은 설정 값을 검사하지 않는다. 관절 이름 오타·누락·중복, 0 이하이거나 유한하지 않은 게인, 100 Hz가 아닌 주기도 그대로 사용한다. `gait_phase_period_s`가 제어 주기의 정수배가 아니면 시작하지 않는다. 관절 이름이 틀리면 프로그램이 잘못된 메모리를 쓸 수 있다. 설정을 바꾼 뒤에는 값을 직접 확인하고 MuJoCo로 검증한다.

## 3. Plain Observation 및 Action

Arm Input과 Leg Input을 순서대로 연결한다. 각 Agent의 Frame은 다음 순서로 구성된다.

1. Base angular velocity (3)
2. Projected gravity (3)
3. Velocity command (3)
4. Gait phase (sin, cos, 2)
5. Joint position offset from default (current joint pos − default joint pos)
6. Joint velocity
7. Previous raw action

각 Agent의 Input은 현재 Frame과 과거 Frame(오래된 순서부터 최신 순서)을 연결한다. `history_length: 5`에서는 Arm 264개, Leg 282개이다. RL 진입 시 History, Previous Action 및 Gait Phase를 초기화한다.

출력 Action은 Arm 11개, Leg 12개 순서이며, YAML의 관절 순서에 따라 실제 관절에 매핑한다.

```text
q_target = default_joint_pos + action_scale * action
```

## 4. Policy 교체

1. 새 ONNX 파일을 `checkpoint/`에 배치하고 `policy_path`를 변경한다.
2. 관절 순서, Observation 구성, 기본 자세, PD gain, Action 배율 및 제어 주기가 학습 환경과 일치하는지 확인한다.
3. Observation 또는 Action의 의미·구성이 달라졌으면 `src/policy.cpp`를 변경한다. Tensor Shape가 동일하더라도 학습 환경과의 정합성을 확인한다.
4. `mode: sim`에서 [build.md](build.md)의 CTest, MuJoCo 검증을 수행한다.

YAML과 ONNX 파일은 프로그램 시작 시 로드된다. 파일만 변경한 경우 재빌드는 필요하지 않으며, 실행 중인 Controller를 정상 종료한 후 다시 실행한다. C++ 소스를 변경했다면 다시 빌드한다.

실물 실행은 [hardware.md](hardware.md)의 사전 조건과 실행 절차를 따른다.
