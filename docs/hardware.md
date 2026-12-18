# 로봇에서 실행하기

> **사람만 실행합니다.** 에이전트와 스크립트는 `mode: hw`로 실행하거나 로봇 네트워크에 접속하지 않습니다.
> 이 절차는 아직 실제 로봇에서 확인되지 않았습니다. 아래의 화면 출력은 프로그램에 들어 있는 문구이며, 숫자와 모드 이름(`ai` 등)은 예시입니다.

전체 순서:

1. 사전 확인 (한 번)
2. 워크스테이션에서 빌드와 시험
3. 로봇 연결과 읽기 전용 점검 (`g1_diagnostics`)
4. `g1_ctrl` 실행: 확인 입력 → 시작 검사 → 자체 제어기 해제 → FixStand
5. 동작 확인: 자세, 비상 정지, FixStand 재진입
6. 종료: Select → 감쇠 → 자체 제어기로 반환
7. 설정을 `mode: sim`으로 되돌림

초기 시험에서는 **RL을 실행하지 않습니다.** 로봇을 지지 장치에 매단 상태에서 FixStand와 정지, 종료만 확인합니다.

## 1. 사전 확인

아래 항목이 하나라도 확인되지 않으면 `g1_ctrl`을 실행하지 않습니다. Passive와 FixStand도 모터 명령입니다.
2026-12-18에 읽기 전용 진단(3절)으로 LowState, 모터 상태, 조종기 버튼과 스틱, 관절각, 골반 IMU를 확인했습니다(연구자 보고). 아래 표의 나머지 항목과 `g1_ctrl`의 실행은 아직 확인되지 않았습니다.

| 항목 | 확인 방법 |
|---|---|
| 정책과 설정 | 워크스테이션에서 `ctest` 통과, 시뮬레이션 회귀 통과. 정책 파일과 게인이 학습 값과 같은지는 시험하지 않음([정책과 설정](policy.md)) |
| Jetson에서 빌드와 시험 | Jetson에서 `ctest` |
| Jetson의 시간 성능 | Jetson에서 `mode: sim`으로 `timeout -k 5 150 build/tests/test_loopback timing`(약 80초, 실제 정책 사용, `ctest`에는 없음): LowCmd 간격 p99 11 ms 이하, deadline miss 0.1 % 이하, write errors 0. 추론 시간(평균, p99, 최대)도 출력됨(합격 기준 미정). 간격은 루프백에서 잰 값이며 로봇 네트워크의 값이 아님. 제어기는 RL 명령의 나이를 제한하지 않음 |
| 기종과 발목 방식 | 3절 `g1_diagnostics`의 `ankle mode`가 `ok`. **`machine type`은 해결되지 않음:** 로봇은 `mode_machine` 4를 보고하고 `g1_ctrl`은 LowCmd에 10을 보냄. Unitree SDK와 예제는 받은 값을 그대로 보냄. 로봇이 10을 받아들이는지 제조사에 확인하거나 송신 값을 정할 때까지 실행하지 않음([설명](architecture.md#이상-조건)) |
| 모터 오류, 온도, 관절 각도의 부호와 영점 | 3절의 `motor status`, `temperature`, `joint` 줄을 로봇의 실제 자세와 비교 |
| IMU 방향 | 로봇을 앞, 옆으로 기울이며 3절의 `pelvis IMU` 중력 방향 비교 |
| 로봇 자체 제어기가 응답함 | 3절의 `motion service`가 `no answer`가 아님 |
| 다른 LowCmd 발행자 없음 | 자체 제어기가 활성이면 그 LowCmd가 보임(3절의 `LowCmd`가 `info`). `g1_ctrl`은 해제 뒤 모든 LowCmd가 멈춰야 시작함. 자체 제어기가 none인데 `LowCmd`가 `PROBLEM`이면 다른 프로그램을 끔 |
| 조종기 버튼 번호와 스틱 방향 | 3절의 `gamepad` 줄: 버튼을 하나씩 누르고, 스틱은 앞·오른쪽이 +, 놓으면 1 % 이내 |
| 조종기가 꺼졌을 때의 값 | 스틱을 기울인 채 조종기를 끄고 3절의 `gamepad packet` 비교: 모두 0이 되는지, 마지막 값이 남는지. **마지막 값이 남으면 RL에서 속도 명령을 쓰지 않음**([설명](architecture.md#조종기-입력)) |
| 조종기 버튼이 로봇 기본 기능과 겹치지 않음 | L2 + ↑, R1 + X, L2 + F1 + B, Select, 두 스틱. 제조사 문서를 확인하고, 로봇을 매단 채 `g1_ctrl` 없이 눌러 로봇이 반응하는지 확인 |
| 펌웨어의 최소 명령 주기(이 제어기는 100 Hz)와 명령이 끊겼을 때의 동작 | 제조사 문의 |
| 이 프로그램과 무관한 물리적 정지 수단 | 실제로 눌러서 확인 |
| 로봇을 매달거나 받친 시험 환경 | 현장 확인 |

## 2. 워크스테이션에서 빌드와 시험

```bash
cmake -S . -B build -DUNITREE_SDK2_DIR=<SDK2 경로> -DONNXRUNTIME_ROOT=<ONNX Runtime 경로>
cmake --build build -j 4
ctest --test-dir build --output-on-failure
```

준비 방법은 [build.md](build.md)에 있습니다. 마지막 줄에 `100% tests passed`가 나와야 합니다. 이 단계는 `config/g1_23dof.yaml`이 `mode: sim`인 상태에서 합니다.

## 3. 로봇 연결과 읽기 전용 점검

로봇과 연결된 인터페이스(설정의 `network_interface`, 현재 `eth0`)로 실행합니다. 이 프로그램은 모터 명령을 보내지 않고, 로봇 자체 제어기를 해제하지도 않습니다.

```bash
build/g1_diagnostics eth0 5
```

5초 동안 듣고 한 번 보고합니다. 출력 예:

```
g1_diagnostics: listening for 5 s
ok       LowState         2500 messages, 500 per second
PROBLEM  machine type     LowState mode_machine 4, g1_ctrl sends 10 in LowCmd (the SDK sends the received value)
ok       ankle mode       mode_pr 0, expected 0 (pitch / roll)
ok       validity         2500 valid, 0 rejected
ok       freshness        longest time without a valid message 4.1 ms
info     motor slots      23 of 23 joints report mode 1, …
info     temperature      hottest winding: left_knee_joint, 41 deg C
info     pelvis IMU       tilt 0.031 rad, gravity in the pelvis frame (0.01, -0.03, -1.00), gyro (0.00, 0.00, 0.00) rad/s
info     torso IMU        tilt 0.029 rad
info     gamepad          buttons seen 0x0000, sticks (0.00, 0.00) (0.00, 0.00)
info     gamepad packet   changed 0 times, last: …
info     joint            slot  0 left_hip_pitch_joint        q  -0.312 rad, dq   0.000 rad/s
…                         (23개 관절)
info     LowCmd           4997 messages; the motion service is active now (it may send them; they must stop after the release)
info     motion service   active mode: ai (g1_ctrl releases it)
g1_diagnostics: 1 problem(s)
```

- 마지막 줄이 `0 problem(s)`이어야 합니다. `PROBLEM`으로 시작하는 줄이 있으면 실행하지 않고 원인을 해결합니다. 위 예는 2026-12-18의 실제 로봇과 같은 상태이며, `machine type`이 해결될 때까지는 실행하지 않습니다.
- `machine type`: 로봇이 보고한 `mode_machine`과 `g1_ctrl`이 LowCmd에 넣는 값입니다. 같지 않으면 `PROBLEM`입니다. 받은 값으로 게인이나 송신 값을 바꾸지 않습니다.
- `motor status` 줄은 오류가 있는 모터만 `PROBLEM`으로 나옵니다.
- `motion service`는 로봇 자체 제어기의 상태입니다.
  - `active mode: <이름>`: 자체 제어기가 켜져 있습니다. `g1_ctrl`이 이를 해제합니다. **이 이름을 적어 둡니다.** 종료할 때 이 모드로 되돌립니다.
  - `active mode: none`: 이미 해제되어 있습니다. 이 경우 종료할 때 되돌릴 모드가 없어 로봇은 힘이 빠진 채로 남습니다.
  - `PROBLEM … no answer`: 자체 제어기가 응답하지 않습니다. `g1_ctrl`도 시작을 거부합니다.
- `LowCmd`: 자체 제어기가 활성이면 그 제어기가 보내는 LowCmd일 수 있어 `info`로 표시합니다(실제 로봇에서 약 1 kHz). 누가 보내는지는 이 도구로 구별할 수 없습니다. `g1_ctrl`은 해제 뒤 LowCmd가 0.5초 동안 없어야 시작합니다. 자체 제어기가 none이거나 응답이 없는데 LowCmd가 있으면 `PROBLEM`입니다. 다른 프로그램을 끕니다.

## 4. 실행

1절의 모든 항목이 확인되고 담당 연구자가 승인한 뒤에만 진행합니다.

### 4.1 준비

1. 로봇을 지지 장치에 매답니다. 자체 제어기가 해제되면 **로봇의 힘이 빠집니다.**
2. 물리적 정지 수단을 손에 닿는 곳에 둡니다. 조종기를 켜고 두 스틱을 놓아 둡니다.
3. `config/g1_23dof.yaml`에서 `mode` 한 줄만 바꿉니다. 이 변경은 커밋하지 않습니다. 인터페이스가 `eth0`이 아니면 `network_interface`도 바꿉니다.

   ```yaml
   mode: hw
   ```

4. 다시 빌드할 필요는 없습니다. 설정은 실행할 때 읽습니다.

### 4.2 실행과 확인 입력

```bash
./build/g1_ctrl
```

정책과 네트워크 정보가 나오고 확인을 묻습니다.

```
g1_ctrl: policy …/checkpoint/agent_92000.onnx
g1_ctrl: THIS CONTROLS THE ROBOT on interface eth0, DDS domain 0.
The robot must be supported, and a stop that does not depend on this program must be in reach.
It releases the robot's own motion controller: the robot goes limp.
If the start checks pass, it moves the joints to the default pose (FixStand) by itself after 2 s.
Type HARDWARE to go on:
```

- 인터페이스가 맞는지 확인합니다.
- 로봇이 매달려 있는지 다시 확인한 뒤 `HARDWARE`를 입력하고 Enter를 누릅니다. **이 입력이 마지막 확인입니다.**
- 다른 것을 입력하면 `g1_ctrl: not confirmed at a terminal, nothing was started`가 나오고 끝납니다. 아무것도 보내지 않았습니다.

### 4.3 시작 검사와 자체 제어기 해제 (약 4초)

```
g1_ctrl: HARDWARE mode, start checks 2 s, release of the motion service, start checks 2 s, nothing is sent yet
g1_ctrl: motion service released (was ai)
```

1. 2초 동안 LowState를 듣고 검사합니다.
2. 자체 제어기를 해제합니다. 해제를 확인할 때까지 최대 3번 보냅니다(한 번에 약 5초).
   - `motion service released (was ai)`: 해제했습니다. **이때 로봇의 힘이 빠집니다.** 괄호 안의 이름이 3절에서 적어 둔 이름과 같은지 봅니다.
   - `motion service already released`: 이미 해제되어 있었습니다.
3. 다시 2초 동안 검사합니다.

해제 뒤의 검사에서는 LowCmd가 모두 멈춰 있어야 합니다. 자체 제어기의 LowCmd는 해제와 함께 멈춰야 하고, 계속 오면 다른 프로그램이 보내는 것으로 보고 `start refused, nothing was sent: another LowCmd publisher`로 끝납니다. 이때 자체 제어기는 이미 해제되었고, 로봇은 그 다른 프로그램의 명령을 받거나 힘이 빠진 상태입니다.

이 단계에서 비상 정지 버튼(L2 + F1 + B), Select, Ctrl-C 중 하나를 누르면 시작하지 않고 끝납니다. 해제 중에 눌러도 다음 해제를 보내지 않고 끝나지만, **이미 보낸 해제는 되돌릴 수 없어 로봇의 힘이 빠져 있을 수 있습니다.**

시작하지 못하면 이유가 한 줄 나오고 끝납니다. 모터 명령은 보내지 않았습니다. 5절의 표에서 이유를 찾아 해결한 뒤 다시 실행합니다.

### 4.4 FixStand (3초)

검사를 통과하면 조종기 안내와 함께 FixStand가 시작됩니다. 버튼을 누를 필요는 없습니다.

```
gamepad: L2 + Up FixStand | R1 + X RL | emergency stop (L2 + F1 + B) Passive | Select exit
         left stick forward: vx | right stick left / right: wz
g1_ctrl: start checks passed, FixStand: moving to the default pose
```

- 관절이 현재 자세에서 기본 자세로 3초 동안 천천히 움직이는지 봅니다. 갑자기 튀면 즉시 비상 정지 버튼을 누릅니다.
- 몸통이 1 rad 넘게 기울어 있으면 FixStand 대신 감쇠(Passive)로 시작합니다.

  ```
  g1_ctrl: start checks passed, Passive: damping is being sent (FixStand refused: bad orientation)
  ```

  로봇의 자세를 바로 하고 L2 + ↑로 FixStand에 들어갑니다.

### 4.5 동작 확인

FixStand가 끝나면(3초 뒤) 다음을 차례로 확인합니다. 버튼을 누를 때마다 한 줄씩 나옵니다.

| 확인 | 조작 | 화면 | 로봇 |
|---|---|---|---|
| 기본 자세 | 없음 | 없음 | 모든 관절이 기본 자세에서 멈춰 있음 |
| 비상 정지 | L2 + F1 + B | `g1_ctrl: FixStand -> Passive: user stop` | 힘이 빠지고 관절이 천천히 처짐(감쇠) |
| 정지 유지 | 버튼을 모두 놓음 | 없음 | 다시 움직이지 않음 |
| RL 거부 | Passive에서 R1 + X | `g1_ctrl: refused: RL: only from FixStand` | 그대로 감쇠 |
| FixStand 재진입 | L2 + ↑ | `g1_ctrl: Passive -> FixStand: user` | 3초 동안 기본 자세로 움직임 |

**초기 시험에서는 R1 + X를 FixStand에서 누르지 않습니다.** RL은 따로 승인받은 뒤, 매단 상태에서 두 스틱을 놓고 FixStand가 끝난 뒤에 R1 + X로 켭니다(`g1_ctrl: FixStand -> RL: user`). 제어기는 FixStand가 끝났는지 확인하지 않습니다. 로봇을 내려놓는 것도 따로 승인받습니다.

### 4.6 종료 (Select)

로봇을 받친 상태에서 Select를 누릅니다. Ctrl-C도 같습니다.

```
g1_ctrl: exit requested: damping, then stop
g1_ctrl: FixStand -> Passive: exit
g1_ctrl: exit sequence complete; publishing stopped
cycles 6012, deadline misses 0, write errors 0
g1_ctrl: control returned to the motion service (ai), damping (SelectMode 0, Damp 0, FSM 1)
```

1. 2초 동안 감쇠 명령을 보냅니다. 이미 Passive였으면 `FixStand -> Passive` 줄은 나오지 않습니다.
2. 모터 명령 송신을 멈춥니다(`publishing stopped`).
3. 실행 통계가 나옵니다. `deadline misses`가 0.1 % 이하인지, `write errors`가 0인지 봅니다.
4. 해제했던 자체 제어기(`ai`)를 다시 켜고, 감쇠 상태(조종기 L2 + B와 같음)로 넘깁니다.
   - **자체 제어기가 켜진 직후, 감쇠가 받아들여지기 전까지 로봇이 움직이는지 지켜봅니다.** 현재 펌웨어에서 처음 확인하는 동작입니다.
   - 마지막 줄이 `control returned … damping`이면 성공이고, 종료 코드는 0입니다.

반환하지 못하면 다음과 같이 나오고 종료 코드 1로 끝납니다. 다른 모드를 켜거나 모터 명령을 다시 보내지 않습니다.

```
g1_ctrl: CONTROL NOT RETURNED: <원인>.
No other mode was selected and no LowCmd is sent: the robot may be limp or in an unknown state of its
own controller. Recover by hand with the robot's own procedure.
```

로봇을 받친 채 원인을 읽고, 조종기나 제조사 앱의 정식 절차로 직접 복구합니다.

종료 코드는 `echo $?`로 볼 수 있습니다.

| 종료 코드 | 뜻 |
|---|---|
| 0 | 요청대로 끝남(반환 성공, 또는 시뮬레이션) |
| 1 | 오류. 시작 거부, 반환 실패 포함 |
| 3 | 제어권을 잃어 송신을 멈추고 끝남. 반환하지 않음 |

### 4.7 설정 되돌리기

`config/g1_23dof.yaml`을 `mode: sim`으로 되돌립니다. `git status`에 이 파일이 나오지 않아야 합니다.

## 5. 화면 문구와 대처

### 시작하지 못함 (모터 명령을 보내지 않음)

| 화면 | 뜻 | 대처 |
|---|---|---|
| `config: mode hw needs a network_interface` | 설정에 인터페이스가 없음 | `network_interface` 입력 |
| `mode hw: standard output must be a terminal window, SSH or a pipe` | 출력이 파일 등으로 돌려짐 | 터미널에서 직접 실행 |
| `start refused, nothing was sent: LowState: none received` | 로봇 상태가 오지 않음 | 케이블, 인터페이스, 로봇 전원 확인. 3절 다시 실행 |
| `start refused, nothing was sent: LowState: no valid message for 20 ms` | 상태가 끊기거나 잘못된 값이 옴 | 3절의 `validity`, `freshness` 확인 |
| `start refused, nothing was sent: stop is pressed` | 검사 중 비상 정지 버튼이 눌림 | 버튼을 놓고 다시 실행 |
| `start refused, nothing was sent: exit requested` | 검사 중 Select 또는 Ctrl-C | 다시 실행 |
| `start refused, nothing was sent: another LowCmd publisher` | 해제 뒤에도(시뮬레이션: 시작 검사 중) 다른 프로그램이 모터 명령을 보냄. **로봇 모드에서는 자체 제어기가 이미 해제됨: 로봇은 그 프로그램의 명령을 받거나 힘이 빠져 있음** | 받친 채 그 프로그램을 끄고 3절의 `LowCmd` 확인. 다른 프로그램이 없는데도 나오면 자체 제어기의 LowCmd가 해제 뒤에도 계속되는 것: 연구자와 상의 |
| `start refused, nothing was sent: motion service not confirmed released` | 해제 뒤 검사에서 자체 제어기 상태를 확인하지 못함 | 3절의 `motion service` 확인 |
| `motion service does not answer; nothing was sent` | 자체 제어기가 응답하지 않음 | 로봇 상태 확인, 3절 다시 실행 |
| `motion service still active (ai) after 3 releases; nothing was sent` | 해제가 받아들여지지 않음 | 로봇의 정식 절차로 상태 확인. 다시 시도하기 전에 연구자와 상의 |
| `release aborted (stop or exit), motion service not released; nothing was sent` | 첫 해제 전에 비상 정지 버튼, Select, Ctrl-C | 다시 실행 |
| `release aborted (stop or exit) during the release, the robot may be limp; nothing was sent` | 해제 중 비상 정지 버튼, Select, Ctrl-C | **로봇의 힘이 빠져 있을 수 있음.** 받친 채 확인 |
| `motion service stopped answering after ReleaseMode, the robot may be limp; nothing was sent` | 해제 뒤 응답이 끊김 | **로봇의 힘이 빠져 있을 수 있음.** 받친 채 확인 |

### 실행 중

| 화면 | 뜻 | 로봇 |
|---|---|---|
| `<모드> -> Passive: user stop` | 비상 정지 버튼 | 감쇠. 버튼을 놓아도 그대로 |
| `<모드> -> Passive: bad orientation` | FixStand나 RL에서 몸통이 1 rad 넘게 기욺 | 감쇠 |
| `<모드> -> Passive: LowState: …` | 로봇 상태가 끊기거나 잘못됨 | 감쇠 |
| `<모드> -> Passive: policy fault: …` | 정책 계산 실패 | 감쇠 |
| `refused: FixStand: bad orientation` | 기운 상태에서 L2 + ↑ | 그대로 감쇠 |
| `refused: RL: only from FixStand` | Passive에서 R1 + X | 그대로 감쇠 |
| `<모드> -> Silent: authority lost; publishing stopped (another LowCmd publisher)` | 다른 프로그램이 모터 명령을 보내기 시작함 | **즉시 송신 중단.** 이후 동작은 펌웨어와 다른 프로그램에 따름 |
| `<모드> -> Silent: authority lost; publishing stopped (motion service not confirmed released)` | 자체 제어기가 다시 켜졌거나 확인되지 않음 | **즉시 송신 중단.** 다시 해제하지 않음 |

제어권을 잃으면(Silent) 감쇠 명령도 보내지 않고 바로 끝납니다. 마지막 줄은 `control not returned: authority was lost`이고 종료 코드는 3입니다.

### 종료할 때 (마지막 줄)

| 화면 | 뜻 |
|---|---|
| `control returned to the motion service (ai), damping (…)` | 반환하고 감쇠를 확인함 |
| `control not returned: no motion mode was active at the start, the robot stays limp` | 시작할 때 자체 제어기가 이미 해제되어 있어 되돌릴 모드가 없음 |
| `control not returned: authority was lost` | 제어권을 잃어 반환하지 않음 |
| `CONTROL NOT RETURNED: motion service does not answer` | 자체 제어기가 응답하지 않음 |
| `CONTROL NOT RETURNED: a motion mode is already active (…), left as it is` | 그사이 다른 모드가 켜져 있어 건드리지 않음 |
| `CONTROL NOT RETURNED: SelectMode(ai) returned …, but CheckMode reports '…'` | 자체 제어기를 켜지 못함 |
| `CONTROL NOT RETURNED: motion service ai is active, but damping is not confirmed after 3 Damp (…)` | 켜졌지만 감쇠를 확인하지 못함. **로봇이 서거나 걷는 상태일 수 있음** |
| `CONTROL NOT RETURNED: the active motion mode changed to '…' during the return` | 반환 중 다른 모드로 바뀜 |
| `CONTROL NOT RETURNED: another LowCmd publisher appeared during the return` | `SelectMode` 직전에 다른 프로그램이 모터 명령을 보냄. 아무것도 선택하지 않음 |
| `CONTROL NOT RETURNED: authority lost after the last command (…), nothing selected` | 송신을 멈춘 뒤 제어권 문제가 생겨 반환하지 않음 |

`CONTROL NOT RETURNED`가 나오면 로봇의 정식 절차로 직접 복구합니다.

## 6. 비상 상황

SSH, tmux, 무선 조종기는 안전장치가 아닙니다. 물리적 정지 수단을 항상 손에 닿는 곳에 둡니다.

| 상황 | 제어기의 동작 | 할 일 |
|---|---|---|
| 버튼을 눌러도 화면에 반응이 없음 | 제어 루프가 멈췄을 수 있음. 새 명령도 정지도 보낼 수 없고, 마지막 명령이 이미 로봇에 전달되었을 수 있음. 제어기는 알려 주지 않음 | **즉시 물리적 정지 수단 사용** |
| 조종기 연결이 끊김 | 비상 정지 버튼을 쓸 수 없음. 속도 명령은 로봇이 보내는 값에 달려 있음(미확인) | Ctrl-C 또는 물리적 정지 수단 |
| tmux 안에서 실행 중 SSH가 끊김 | **계속 제어함.** 조종기는 쓸 수 있고 Ctrl-C는 쓸 수 없음 | 조종기로 정지·종료하거나 물리적 정지 수단 |
| tmux 없이 실행 중 SSH가 끊김 | 터미널이 닫힌 신호(SIGHUP)를 받으면 2초 감쇠 뒤 종료하고 반환. 서버가 끊김을 알아챌 때까지 늦어질 수 있음 | 로봇을 받치고 기다리거나 물리적 정지 수단 |
| 제어기가 강제 종료됨(kill -9 등) | 즉시 송신 중단. 반환하지 않음. 이후 동작은 펌웨어에 따름(미확인) | 로봇을 받치고 정식 절차로 복구 |

## 7. 아직 확인되지 않은 것 (첫 실기 시험에서 관찰)

- **LowCmd의 `mode_machine`:** 로봇은 4를 보고하고 `g1_ctrl`은 10을 보냄. 로봇이 받아들이는지, 어떤 값을 보내야 하는지(1절)
- 현재 펌웨어에서 `ReleaseMode`로 자체 제어기가 해제되는지, 해제 뒤 로봇이 어떻게 되는지(4.3)
- 자체 제어기의 LowCmd(활성일 때 약 1 kHz, 2026-12-18 관찰)가 해제 뒤 멈추는지. 멈추지 않으면 `start refused … another LowCmd publisher`로 매번 거부됨
- 해제 뒤에도 조종기의 기본 기능(L2 + B 등)이 남는지
- 반환할 때 `SelectMode` 직후 로봇이 어떤 상태로 시작하는지, `Damp`가 받아들여지는지(4.6)
