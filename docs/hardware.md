# Unitree G1 HW Deployment

대상: Unitree G1 23-DoF / Jetson Orin NX

> 실험 전, 로봇을 지지 장치에 고정하고, 프로그램과 독립적인 물리적 정지 수단을 확보한다.

## 0. 실행 절차 선택

| 상황 | 실행할 절차 |
| --- | --- |
| 최초 설치, 새 Jetson 또는 로봇 | A. 전체 검증 |
| SDK, Firmware, Controller, Policy, PD gain, 통신 설정 변경 | [build.md](build.md)의 Simulation 검증과 A의 영향 범위 재검증 |
| 최초 검증 성공 후 동일 코드·환경·설정으로 반복 시험 | B. 간단 실행 |

**Workflow**

- Start: LowState 검증 → 공식 Motion Service 해제 → 외부 LowCmd 부재 및 해제 확인 → FixStand.
- End: Passive → 자체 LowCmd 송신 중단 → 기존 Motion Service 복구 → 공식 Damping.

## A. 최초 수행 — 전체 검증

### A1. Build 및 Offline 검증

[build.md](build.md)의 환경 점검, Dependency, Configure/Build, CTest 및 Timing Benchmark를 마친다. 정책 파일과 관절 순서·PD 설정은 [policy.md](policy.md)에 따라 확인한다.

### A2. HW 진단 및 사전 조건

가장 먼저, 진단 도구를 사용한다.

```bash
cd ~/Repos/G1
ip -br addr show eth0
./build/g1_diagnostics eth0 5
```

| 항목 | 확인 기준 |
| --- | --- |
| Interface | 로봇 네트워크 연결 및 IP 확인(기본 Interface: eth0) |
| LowState | 정상 수신 |
| Validity | 데이터 유효, rejected 여부 확인 |
| Freshness | 유효 State가 끊기지 않음(Controller의 State timeout 20 ms 이내) |
| PR Mode | `mode_pr = 0` (Pitch/Roll) |
| Machine type | 실제 G1 23-DoF 기종 및 LowState 수신값 확인 |
| Motor | 23개 관절 슬롯 및 모터 오류·온도 확인 |
| IMU / 관절 | 실제 자세, 축, 부호 및 영점 정합성 |
| Gamepad | 버튼 수신, 스틱 방향 및 중립 |
| Motion Service | 응답 및 기존 active mode 확인 |
| LowCmd | 다른 Controller 없음, 공식 서비스 해제 뒤 기존 발행이 중단되어야 함 |
| 최종 | `0 problem(s)` |


최초 실행이나 관련 환경 변경 시 추가로 확인할 사항:

- Gamepad 단독 버튼, 스틱 부호(앞·오른쪽이 +), 중립(1% 이내), 조종기 연결 해제 시 마지막 값이 남는지 확인.
- 조종기 기본 기능과 자체 바인딩의 중복 및 우선권을 제조사 문서와 현장 안전 절차에 따라 확인한다.
- 로봇을 안전하게 지지하고 독립 정지 수단의 동작, 주변 공간, 조종기 중립 및 다른 Controller 미실행을 확인한다.

각 사전 조건이 충족되어야 다음 단계로 진행한다.

### A3. HW Mode 설정 및 Controller 실행

`config/g1_23dof.yaml`의 다음 항목을 확인한다. 기존 학습 설정은 변경하지 않는다.

```yaml
mode: hw
network_interface: "eth0"
control_frequency_hz: 100
```

Mode만 변경한 경우 재빌드는 필요하지 않으며, 곧바로 아래 명령어를 통해 Controller를 실행한다.

```bash
grep -E '^(mode|network_interface|control_frequency_hz|policy_path):' config/g1_23dof.yaml
./build/g1_ctrl
```

실행 확인 프롬프트:

```text
g1_ctrl: policy .../checkpoint/agent_92000.onnx
g1_ctrl: THIS CONTROLS THE ROBOT on interface eth0, DDS domain 0.
The robot must be supported, and a stop that does not depend on this program must be in reach.
It releases the robot's own motion controller: the robot goes limp.
If the start checks pass, it moves the joints to the default pose (FixStand) by itself after 2 s.
Type HARDWARE to go on:
```

인터페이스, Policy, 로봇의 물리적 지지 상태 및 독립 정지 수단을 다시 확인하고 `HARDWARE`를 입력한다. 다른 입력은 실행을 취소하게끔 되어있다.

### A4. 제어권 인수 및 FixStand 진입

예상 출력:

```text
g1_ctrl: HARDWARE mode, start checks 2 s, release of the motion service, start checks 2 s, nothing is sent yet
g1_ctrl: motion service released (was ai)
g1_ctrl: start checks passed, FixStand: moving to the default pose
```

1. LowState 시작 검사(2초).
2. 공식 Motion Service 해제. **이때 로봇의 힘이 빠질 수 있다.**
3. 해제 후 재검사(2초). 공식 서비스 해제 확인 및 외부 LowCmd가 최소 0.5초 동안 없는지 확인.
4. 자동 FixStand 진입 후 3초간 현재 관절각에서 Default Pose로 보간하여 Tracking.

몸통 기울기가 1 rad를 초과하여 FixStand가 거부되면 Passive로 시작할 수 있다. 오류 또는 비정상적인 움직임이 발생하면 안전 상태를 확보하고 원인을 해결한다.

### A5. Joystick 및 모드 검증 (RL 제외)

Gamepad 바인딩:

| 입력 | 기능 | 기대 동작 |
| --- | --- | --- |
| 입력 없음 | 최초 FixStand | Default Pose 유지 |
| L2 + ↑ | FixStand 요청 | Passive → FixStand |
| Select | 정상 종료 | 감쇠 후 제어권 반환 |
| R1 + X | RL 요청 | 최초 검증에서는 사용하지 않음 |
| L2 + F1 + B | 로봇 자체 비상 정지 | 로봇의 힘이 빠지고 재부팅 전까지 유지. 제어기는 반응하지 않음 |

FixStand 완료 후 자세 유지를 확인한다. 비상 정지 후에는 제어기가 계속 실행되므로 Select로 종료하고, 로봇을 재부팅해야 다시 실행할 수 있다. 비상 정지 상태에서 제어권이 반환되는지는 확인되지 않았으므로 반환 로그와 실제 상태를 확인한다.

Passive는 Kp=0의 감쇠 명령을 계속 송신하며 Silent는 송신 중단이다. 

### A6. Select 정상 종료 및 제어권 반환

로봇을 지지한 채 Select를 누른다. Ctrl-C 역시 정상 종료 경로다.

예상 출력:

```text
g1_ctrl: exit requested: damping, then stop
g1_ctrl: FixStand -> Passive: exit
g1_ctrl: exit sequence complete; publishing stopped
cycles ..., deadline misses ..., write errors ...
g1_ctrl: control returned to the motion service (ai), damping (SelectMode 0, Damp 0, FSM 1)
```

1. 약 2초 동안 Passive 명령 송신 후 송신 중단(이미 Passive인 경우 전환 로그 생략).
2. 기존 Unitree Motion Service 복구.
3. 공식 Damping Mode(L2 + B에 대응) 확인.

이후, 마지막 반환 로그와 실제 로봇 상태를 함께 확인한다.

```bash
echo $?
```

| 종료 코드 | 의미 |
| --- | --- |
| 0 | 정상 종료(반환 로그 및 실제 상태도 확인) |
| 1 | 시작 거부 또는 반환 실패 등 오류 |
| 3 | 제어권 상실로 송신 종료, 반환하지 않음 |

반환 실패 시 자체 LowCmd를 재개하거나 다른 Motion Mode를 강제로 선택하지 않는다. 지원 장치를 유지하고 제조사의 공식 복구 절차를 따른다.


## B. 반복 수행 — 간단 실행

전체 최초 검증을 마쳤고 검증된 Binary, SDK, Firmware, Policy, 설정, 로봇 및 입력 장치가 동일한 경우에 적용한다. 전체 Build/CTest/Timing을 매번 반복하지 않되 현장 안전 조건과 읽기 전용 진단은 생략하지 않는다.

### B1. 환경 및 HW 진단

```bash
cd ~/Repos/G1
git status -sb
git log -1 --oneline
ip -br addr show eth0
./build/g1_diagnostics eth0 5
```

진단 결과가 0 problems이며 A2의 현장 조건을 충족하는지 확인한다. 코드나 환경이 바뀌면 [build.md](build.md)의 재검증 기준을 적용한다.

### B2. 실행

YAML을 `mode: hw`로 변경하고 A3의 절차대로 실행한다.

```bash
grep -E '^(mode|network_interface|control_frequency_hz):' config/g1_23dof.yaml
./build/g1_ctrl
```

A3의 확인 입력을 그대로 적용하며 FixStand 진입을 확인한다.

### B3. 종료

A6에 따라 Select로 종료하고 송신 중단, 제어권 반환 및 공식 Damping 확인, 종료 코드 확인을 수행한다.

## C. 이상 상황 및 대처

### 시작 거부

| 로그 | 확인 및 조치 |
| --- | --- |
| `config: mode hw needs a network_interface` | 실제 로봇과 연결된 Interface 확인 |
| `start refused ... LowState: none received` / `no valid message for 20 ms` | 네트워크 및 읽기 전용 진단 확인 |
| `start refused ... exit requested` | 현장 상태와 원인 확인, 재가동 승인 전 재실행하지 않음 |
| `start refused ... another LowCmd publisher` | 공식 해제 후에도 LowCmd가 남음. 받친 채 발행자와 공식 서비스 상태 확인 |
| `motion service not confirmed released` / `motion service does not answer` / `still active ... after 3 releases` | 제어권 해제 확인 실패. 공식 절차로 상태 확인 |
| `release aborted ...` / `motion service stopped answering after ReleaseMode` | 해제 중 종료·응답 단절. 로봇이 힘을 잃었을 수 있으므로 지지 상태 유지 |

### 실행 및 종료 중

| 로그 또는 상황 | 의미 / 대처 |
| --- | --- |
| `-> Passive: bad orientation` / `LowState: ...` / `policy fault: ...` | 감쇠 전환. 원인을 확인하고 재가동 승인 전 재진입하지 않음 |
| `refused: RL: only from FixStand` / `refused: FixStand: bad orientation` | 모드 전환 거부 |
| `-> Silent: authority lost; publishing stopped` | 제어권 상실, 즉시 송신 중단 및 반환하지 않음 |
| `control not returned: no motion mode was active at the start` | 시작 전에 해제 상태였음. 복구할 기존 서비스 없음 |
| `CONTROL NOT RETURNED` | 서비스 응답/복구/Damping 확인/외부 발행자 등의 오류. 물리적 지지를 유지하며 공식 절차로 복구 |
| 조종기나 터미널이 응답하지 않음, 예상 밖 움직임 | 즉시 독립 물리 정지 수단 사용 |
| SSH 연결 끊김 | tmux 내부에서는 제어가 계속될 수 있고, SIGHUP 기반 종료도 지연될 수 있음 |
| 강제 종료(kill -9 등) | 즉시 송신 중단, 제어권 반환 없음. 이후 동작은 펌웨어에 따름 |
