# G1 온보드 제어기

학습된 강화학습 정책으로 Unitree G1 Edu+ 23-DoF(`mode_machine` 10)를 제어하는 C++17 프로그램입니다. 로봇의 Jetson에서 실행합니다.
시뮬레이션과 사전 검증은 별도 저장소 [AISL-MuJoCo](https://github.com/DiligentYoon/AISL-MuJoCo)의 `g1_sim`을 사용합니다.

> **현재 상태:** 워크스테이션에서 단위 시험과 MuJoCo 시뮬레이션까지 확인했습니다. Jetson 빌드와 실제 로봇 실행은 **아직 하지 않았습니다.** 로봇에서 실행하기 전에 [docs/hardware.md](docs/hardware.md)의 확인 항목을 모두 마쳐야 합니다.

| 프로그램 | 역할 |
|---|---|
| `g1_ctrl` | 제어기. 모터 명령을 보내는 유일한 프로그램 |
| `g1_diagnostics` | 로봇 상태 점검 보고 (읽기 전용) |

## 동작 방식

스레드 하나가 100 Hz로 아래 순서를 반복합니다. 정책도 같은 주기로 한 번씩 실행됩니다.

```
상태·입력 읽기 → 안전 검사와 상태기계 → 명령 계산 (RL이면 추론) → 전송 직전 확인 → 명령 전송 → 다음 주기까지 대기
```

토크는 모터 안의 PD 제어기가 계산합니다. 제어기는 목표 각도 `q = q_default + 0.5 × action`과 학습에 쓴 게인을 보냅니다.

```
시작 검사 (2초) ──통과──> Passive ──L2 + ↑──> FixStand ──R1 + X (3초 뒤)──> RL
       └──실패──> 전송 없이 종료  ^───────────────────┴── 정지(L2 + B) 또는 이상 ──┘     제어권 상실 → Silent (전송 중단, 종료)
```

| 상태 | 로봇의 동작 |
|---|---|
| Passive | 감쇠만 작용. **서 있지 못하고 주저앉음** |
| FixStand | 3초 동안 기본 자세로 이동. **균형 제어가 없으므로 로봇을 매달거나 받쳐야 함** |
| RL | 정책 실행. 속도 명령 0이 정지 자세를 보장하지는 않음 |
| Silent | 아무것도 보내지 않음. 프로그램 종료 |

자세한 구조와 안전 조건은 [docs/architecture.md](docs/architecture.md)에 있습니다.

## 빌드

필요한 것: CMake 3.16 이상, GCC 9.4 이상, `libyaml-cpp-dev`, [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2), ONNX Runtime 1.22.0 공식 CPU 패키지. 버전과 준비 방법은 [docs/build.md](docs/build.md)를 참고합니다.

```bash
cmake -S . -B build -DUNITREE_SDK2_DIR=<SDK2 경로> -DONNXRUNTIME_ROOT=<ONNX Runtime 경로>
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # 로봇이 필요 없음
```

검증한 정책 파일은 저장소에 없습니다. 따로 받아 `checkpoint/agent_92000_mode10.onnx`로 복사합니다. 저장소에 있는 `checkpoint/agent_92000.onnx`는 이전 초안의 파일이며 사용하지 않습니다. 정책을 바꾸는 방법은 [docs/policy.md](docs/policy.md)에 있습니다.

## 시뮬레이션에서 실행

AISL-MuJoCo에서 `build/g1_sim --band on --gamepad`를 실행한 뒤, 다른 터미널에서 실행합니다. 명령행 인자는 없습니다. 모든 설정은 `config/g1_23dof.yaml`에 있고, 기본값은 `mode: sim`(DDS 도메인 1, `lo` 고정)입니다.

```bash
./build/g1_ctrl
```

조작은 로봇의 무선 조종기로만 합니다. 조종기 입력은 `LowState.wireless_remote`로 들어오고, 시뮬레이터는 같은 자리에 가상 조종기 입력을 채웁니다. 제어기는 로봇과 시뮬레이션에서 같은 코드로 읽습니다.

| 조종기 | 기능 | `g1_sim` 터미널의 키 |
|---|---|---|
| L2 + ↑ | FixStand | `f` |
| R1 + X | RL | `r` |
| **L2 + B** | **정지 (Passive)** | `스페이스` |
| Select | 2초 감쇠 후 종료 | `q` |
| 왼쪽 스틱 앞으로 | 전진 속도 `vx` 0 ~ 1.5 m/s (뒤로 당기면 0) | `w` / `s` |
| 오른쪽 스틱 좌우 | 회전 속도 `wz` 왼쪽 +1 ~ 오른쪽 −1 rad/s | `a` / `d` |

속도 명령은 스틱을 기울인 만큼 비례하고, 스틱을 놓으면 0입니다. 가상 조종기의 스틱은 놓은 자리에 머무르며 `c`로 가운데로 돌립니다. `g1_ctrl` 터미널에서는 Ctrl-C(2초 감쇠 후 종료)만 쓸 수 있습니다.

**실행하면 2초 동안 시작 검사를 하고, 통과하면 버튼을 누르지 않아도 Passive(감쇠) 명령을 보내기 시작합니다.** 검사에 실패하면 이유를 출력하고 아무것도 보내지 않은 채 종료합니다.

## 로봇에서 실행

사람만 실행합니다. `mode: hw`와 `network_interface`를 설정하고 실행하면 확인 입력을 받은 뒤에 시작합니다. 확인 항목과 순서는 [docs/hardware.md](docs/hardware.md)를 따릅니다. 먼저 읽기 전용 점검을 합니다.

```bash
build/g1_diagnostics <인터페이스>
```

## 구성

```
config/       로봇·정책 설정(g1_23dof.yaml). training/은 시험에서만 쓰는 학습 값
include/ src/ 제어기
  types          공통 자료형, 관절과 모터 슬롯의 대응
  config         설정 구조체와 YAML 읽기 (시작할 때 한 번)
  io             DDS 수신, 메시지 검사
  gamepad        조종기 패킷 해석, 버튼과 스틱의 기능
  command_publisher  명령 전송, 다른 프로그램의 명령 감지
  joint_command  Passive, FixStand, RL 명령 생성
  policy         관측, ONNX 추론, 관절 목표
  fsm            상태기계와 모든 안전 판단
  authority      로봇 자체 제어기의 상태 조회
  controller     100 Hz 제어 루프, 로봇 모드 확인 입력
tools/        g1_diagnostics, Jetson 환경 점검 스크립트
tests/        시험
```
