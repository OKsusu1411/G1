# G1 온보드 제어기

학습된 강화학습 정책으로 Unitree G1 Edu+ 23-DoF(Explore 앱의 기종 10)를 걷게 하는 C++17 제어기입니다. 로봇의 Jetson에서 실행하며, 같은 프로그램을 MuJoCo 시뮬레이터 [AISL-MuJoCo](https://github.com/DiligentYoon/AISL-MuJoCo)에서 먼저 시험할 수 있습니다.

> **현재 상태:** 시험과 MuJoCo 시뮬레이션으로 확인했습니다. 실제 로봇 제어는 **아직 검증되지 않았습니다.**

## 핵심 기능

- **조종기 하나로 조작:** 자세 잡기, 보행, 속도 조절, 종료를 모두 Unitree 무선 조종기로 합니다. 비상 정지는 로봇 자체 기능을 씁니다.
- **100 Hz 단일 제어 루프:** 상태 읽기, 정책 추론, 명령 전송을 한 스레드가 순서대로 실행합니다. 모든 명령은 그 주기에 읽은 상태로 계산합니다.
- **이상이 생기면 감쇠로 전환:** 상태 수신이 끊기거나 정책이 실패하면 자동으로 Passive가 되고, 스스로 복귀하지 않습니다.
- **모터를 혼자 제어할 때만 동작:** 로봇 자체 제어기나 다른 프로그램이 모터를 제어하면 시작하지 않고, 도중에 나타나면 전송을 멈춥니다.
- **시뮬레이션과 로봇이 같은 코드:** 조종기 입력까지 같은 메시지로 받습니다. 다른 것은 네트워크와 로봇 자체 제어기의 인수·반환뿐입니다.

## 동작 방식

```mermaid
flowchart LR
  Check["시작 검사<br/>2초, 전송 없음"] -->|"통과"| FixStand["FixStand<br/>기본 자세로 이동"]
  Check -->|"실패"| Refused["종료"]
  FixStand -->|"R1 + X"| RL["RL<br/>정책 실행"]
  FixStand -->|"이상"| Passive["Passive<br/>감쇠만"]
  RL -->|"이상"| Passive
  Passive -->|"L2 + ↑"| FixStand
  Any["모든 상태"] -->|"Select"| Exit["Passive 2초<br/>후 Terminated"]
  Any -->|"제어권 상실"| Terminated["Terminated<br/>즉시 송신 중단"]
```

| 상태 | 로봇의 동작 | 주의 |
|---|---|---|
| Passive | 관절 감쇠만 작용 | **서 있지 못하고 주저앉음** |
| FixStand | 3초 동안 기본 자세로 이동 | **균형 제어가 없음.** 로봇을 매달거나 받쳐야 함. 3초가 지나기 전에도 RL을 켤 수 있음 |
| RL | 정책이 100 Hz로 관절 목표를 계산 | 속도 명령 0이 정지 자세를 보장하지는 않음 |
| Terminated | 명령 송신을 끝내고 프로그램 종료 | 정상 종료이면 로봇 모드에서 자체 제어기에 제어권을 반환 |

RL에서는 목표 각도 `q = q_default + 0.5 × action`과 학습에 쓴 게인을 보내고, 토크는 모터 안의 PD 제어기가 계산합니다.

## 조작

| 조종기 | 기능 | 시뮬레이터 키 |
|---|---|---|
| L2 + ↑ | FixStand (Passive에서) | `f` |
| R1 + X | RL (FixStand에서만) | `r` |
| Select | 2초 감쇠 후 종료 (로봇 모드: 로봇 자체 제어기의 감쇠로 넘김) | `q` |
| 왼쪽 스틱 앞으로 | 전진 0 ~ 1.5 m/s (후진 없음) | `w` / `s` |
| 오른쪽 스틱 좌우 | 회전 −1 ~ +1 rad/s (왼쪽이 +) | `a` / `d` |

속도는 스틱을 기울인 만큼 비례합니다. 종료는 항상 다른 버튼보다 우선합니다. 터미널의 Ctrl-C도 2초 감쇠 후 종료합니다.

**비상 정지는 로봇 자체 기능(조종기 L2 + F1 + B)을 씁니다.** 누르면 로봇의 힘이 빠지고, 로봇을 재부팅하기 전까지 이 제어기의 명령을 무시합니다. 제어기는 이 버튼에 반응하지 않고 계속 실행되므로, 비상 정지 뒤에는 Select로 종료합니다. 시뮬레이터에는 이 기능이 없으므로 `q`로 종료합니다.

## 빠른 시작: 시뮬레이션

**1. 빌드.** CMake 3.16 이상, GCC 9.4 이상, `libyaml-cpp-dev`, [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2), ONNX Runtime 1.22.0(CPU)이 필요합니다. 준비 방법은 [docs/build.md](docs/build.md)에 있습니다.

```bash
cmake -S . -B build -DUNITREE_SDK2_DIR=<SDK2 경로> -DONNXRUNTIME_ROOT=<ONNX Runtime 경로>
cmake --build build -j 4
(cd build && ctest --output-on-failure)        # 로봇이 필요 없음
```

**2. 정책.** 사용하는 정책은 저장소의 `checkpoint/agent_92000.onnx`입니다. 바꾸는 방법은 [docs/policy.md](docs/policy.md)에 있습니다.

**3. 설정 확인.** `config/g1_23dof.yaml`이 `mode: sim`인지 확인합니다. 실행 인자는 없고 모든 설정이 이 파일에 있습니다.

**4. 실행.** 터미널 두 개를 사용합니다. 가상 조종기(`--gamepad`)를 지원하는 AISL-MuJoCo가 필요합니다.

```bash
./build/g1_sim --band on --gamepad      # 터미널 1: AISL-MuJoCo 폴더에서
./build/g1_ctrl                         # 터미널 2: 이 폴더에서
```

**5. 걷기.** 조작 키는 모두 터미널 1에서 누릅니다.

1. 터미널 2에 `start checks passed, FixStand`가 나오면 로봇이 스스로 기본 자세로 움직입니다. 제어기는 기다리지 않으므로 3초 동안 기본 자세에 닿을 때까지 직접 기다립니다.
2. `8`을 12번 눌러 로봇을 바닥에 내립니다.
3. `r`로 정책을 켜고 `9`로 로봇을 매단 밴드를 풉니다.
4. `w` `s` `a` `d`로 걷고, `c`로 두 스틱을 가운데로 돌립니다.
5. `q`로 종료합니다.

> 시작 검사를 통과하면 **버튼을 누르지 않아도 FixStand로 들어가 관절이 기본 자세로 움직이기 시작합니다.** 로봇을 매달거나 받친 상태에서 시작합니다. RL은 R1 + X를 눌러야만 켜집니다. 검사에 실패하면 이유를 출력하고 아무것도 보내지 않은 채 종료합니다.

## 안전 동작

| 상황 | 제어기의 반응 |
|---|---|
| 유효한 LowState가 20 ms 넘게 없음, 추론 실패 | Passive |
| 다른 프로그램이나 로봇 자체 제어기가 모터를 제어함 | 전송을 멈추고 종료 |
| Select, Ctrl-C, 터미널 종료 | 2초 감쇠 후 전송 중단. 로봇 모드에서는 시작 때 해제한 자체 제어기를 다시 켜고 감쇠 상태로 넘긴 뒤 종료 |

넘어짐(몸통 기울기)은 감지하지 않으므로, 로봇이 넘어져도 제어기는 FixStand나 RL을 계속합니다. 제어기가 멈추면 감쇠 명령도 보낼 수 없습니다. **로봇의 비상 정지와, 이 프로그램과 무관한 물리적 정지 수단이 반드시 필요합니다.** 구조와 동작은 [docs/architecture.md](docs/architecture.md)에 있습니다.

## 로봇에서 실행

**사람만 실행합니다.** 먼저 [docs/hardware.md](docs/hardware.md)의 확인 항목을 모두 마치고 그 절차를 따릅니다. `HARDWARE`를 입력하면 제어기가 로봇 자체 제어기를 해제하므로 **로봇의 힘이 빠집니다.** 반드시 매단 상태에서 입력하고, 초기 시험에서는 RL을 실행하지 않습니다.

로봇 상태는 읽기 전용 프로그램으로 먼저 점검합니다. 이 프로그램은 모터 명령을 보내지 않습니다.

```bash
./build/g1_diagnostics eth0 5      # 인터페이스, 수신 시간 [s]
```

## 코드 구조

`src/controller.cpp`의 `run_cycle()`부터 읽으면 한 주기의 흐름이 보입니다.

| 파일 (`include/`, `src/`) | 역할 |
|---|---|
| `controller` | 100 Hz 제어 루프 |
| `fsm` | 상태 전환, 이상 판단(제어권, 종료, LowState), FixStand 관절 목표 |
| `gamepad` | 조종기 입력 해석, 버튼과 스틱의 기능 |
| `policy` | 관측 구성, ONNX 추론, RL 관절 목표 |
| `command_publisher` | 모터 측 PD 명령(LowCmd) 구성과 전송 |
| `io` | 로봇 상태 수신과 검사 |
| `authority` | 로봇 자체 제어기의 해제(시작 시 1회), 감시, 반환(정상 종료 시 1회, 감쇠로) — 로봇 모드만 |
| `config`, `types` | 설정 읽기, 공통 자료형 |

`config/`는 로봇과 정책 설정, `tools/`는 점검 프로그램과 스크립트, `tests/`는 시험입니다.

## 문서

| 문서 | 내용 |
|---|---|
| [architecture.md](docs/architecture.md) | 모듈 구성, 시작 절차, 제어 루프, FSM, 제어권 관리 |
| [build.md](docs/build.md) | 의존성, 빌드, 오프라인 시험, Timing Benchmark |
| [policy.md](docs/policy.md) | 정책 파일, 설정 항목, 관측과 행동, 정책 교체 |
| [hardware.md](docs/hardware.md) | 실기 진단, 실행과 종료 절차, 이상 상황 대처 |
