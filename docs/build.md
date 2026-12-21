# Build & Offline Validation

대상 환경: Unitree G1 23-DoF / Jetson Orin NX / Ubuntu 20.04 / ARM64

제어기를 최초 설치하거나 SDK, Controller, Policy 및 개발 환경을 변경했을 때 수행한다. 실제 로봇 구동 절차는 [hardware.md](hardware.md)를 따른다.

## 1. 환경 및 Repository 확인

Jetson 터미널에서 실행한다. 설치 위치에 맞게 아래 경로를 변경한다.

```bash
cd ~/Repos/G1
git status -sb
git log -1 --oneline
bash tools/deploy/check_onboard_env.sh
```

사용할 Branch가 올바른지 확인하고, 로컬 작업이 정리된 상태에서 필요한 경우 동기화한다.

```bash
git pull --ff-only
```

## 2. Dependency 점검

```bash
ls ~/Repos
git -C ~/Repos/unitree_sdk2 log -1 --oneline
ls ~/Repos/unitree_sdk2/lib/aarch64/
dpkg-query -W libyaml-cpp-dev
ls -d ~/onnxruntime* 2>/dev/null
```

| Dependency | 버전 |
| --- | --- |
| [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2) | 2.0.0, commit `b7fec60`, `~/<unitree_sdk2>/lib/aarch64/libunitree_sdk2.a` |
| yaml-cpp | Ubuntu 20.04의 `libyaml-cpp-dev` 0.6.2 (또는 0.8.0) |
| [ONNX Runtime](https://github.com/microsoft/onnxruntime/releases/tag/v1.22.0) | 1.22.0 Linux ARM64 CPU |

ONNX Runtime이 없는 경우 다음과 같이 다운로드하고 압축을 해제한다. 시스템 전체에 설치할 필요는 없다.

```bash
cd ~
curl -fL -o onnxruntime-linux-aarch64-1.22.0.tgz \
  https://github.com/microsoft/onnxruntime/releases/download/v1.22.0/onnxruntime-linux-aarch64-1.22.0.tgz
echo 'bb76395092d150b52c7092dc6b8f2fe4d80f0f3bf0416d2f269193e347e24702  onnxruntime-linux-aarch64-1.22.0.tgz' | sha256sum -c - \
  && tar -xzf onnxruntime-linux-aarch64-1.22.0.tgz
cat ~/onnxruntime-linux-aarch64-1.22.0/VERSION_NUMBER
```

워크스테이션에서는 해당 CPU 아키텍처에 맞는 SDK2 및 ONNX Runtime 패키지를 사용한다. \
Jetson ARM64 배포 라이브러리의 요구 버전(ONNX: GLIBC 2.27 / GLIBCXX 3.4.22, SDK DDS: GLIBC 2.17 / GLIBCXX 3.4.26)은 Ubuntu 20.04의 glibc 2.31 / GLIBCXX 3.4.28과 호환된다.

## 3. Configure 및 Build

```bash
cd ~/Repos/G1
cmake -S . -B build \
  -DUNITREE_SDK2_DIR="$HOME/Repos/unitree_sdk2" \
  -DONNXRUNTIME_ROOT="$HOME/onnxruntime-linux-aarch64-1.22.0"
cmake --build build -j 4
```

- `cmake -S . -B build`: 소스·빌드 디렉터리 및 Dependency 경로 지정.
- `cmake --build build -j 4`: 최대 4개 작업으로 컴파일 및 링크.

| 빌드 결과물 | 역할 |
| --- | --- |
| `build/g1_ctrl` | Onboard Controller |
| `build/g1_diagnostics` | HW 실행 전 읽기 전용 진단 |
| `build/tests/` | Offline Test 및 Timing Benchmark |

빌드 후 SDK/ONNX 라이브러리 로딩 경로와 Policy 파일을 확인한다.

```bash
ldd build/g1_ctrl | grep -E 'ddsc|onnx|not found'
grep '^policy_path:' config/g1_23dof.yaml
test -f checkpoint/walk_policy.onnx && echo "policy exists"
```

`not found`가 없어야 한다. Policy 파일명은 YAML의 `policy_path`와 일치시킨다(위 명령은 현재 Policy 기준).

ROS 2는 `LD_LIBRARY_PATH`에 별도의 CycloneDDS를 추가할 수 있다. 실행 파일의 RPATH로 SDK DDS를 먼저 찾으며 `test_libraries`가 이를 확인한다. \
SDK2 또는 ONNX Runtime 경로를 옮기면 다시 Configure/Build한다.

## 4. Offline Simulation Test

워크스테이션의 CTest 및 MuJoCo 검증을 먼저 수행한다. Jetson에서도 Simulator와 다른 loopback Controller를 종료하고, `config/g1_23dof.yaml`의 `mode: sim`을 유지한 상태에서 실행한다.

```bash
grep -E '^(mode|control_frequency_hz):' config/g1_23dof.yaml
(cd build && ctest --output-on-failure)
```

Jetson CMake 3.16과 호환되는 명령이다. 시험은 실제 로봇 대신 Simulation DDS(domain 1, `lo`)를 사용한다.

| 주요 테스트 | 목적 |
| --- | --- |
| test_config, test_console | 설정 로딩 및 콘솔 |
| test_gamepad, test_fsm, test_io | 입력, 모드 전환 및 통신 |
| test_policy | 기본 Policy 동작 및 실제 ONNX 호출 |
| authority_release / authority_return | 모의 Motion Service 인수·반환 |
| loopback_* | DDS 통신, Fault, 종료, 외부 명령 대응 |
| test_tools, tools_are_read_only, test_libraries | 진단 도구 및 라이브러리 |


## 5. Policy Inference Runtime 성능 검증

실제 ONNX Policy를 포함한 100 Hz Control Loop의 시간 성능을 확인한다. `mode: sim` 상태에서만 실행한다.

```bash
timeout -k 5 150 build/tests/test_loopback timing
```

| 지표 | Passed 기준 |
| --- | --- |
| FixStand LowCmd 간격 p99 | 11 ms 이하 |
| RL LowCmd 간격 p99 | 11 ms 이하 |
| Deadline miss | 0.1% 이하 |
| Write errors | 0 |
| ONNX 추론 | 평균/p99/최대 시간 기록 및 10 ms 예산 검토 |
| Timing checks | 실패 없음 |


## 6. 재빌드 및 재검증 기준

| 상황 | 필요한 작업 |
| --- | --- |
| 최초 설치 또는 새 Jetson | 1~5절 전체 수행 |
| 검증된 Binary, 환경 및 설정이 동일함 | Build/Offline Test 반복 생략 |
| 동일 환경에서 소스 변경 | `cmake --build build -j 4` 후 관련 CTest 및 Timing 검증 |
| SDK/ONNX 경로 또는 CMake 변경 | 3절 Configure부터 재실행 |
| Controller/Policy/PD gain/Firmware/DDS/안전 처리 변경 | 영향 범위에 해당하는 Offline/Timing 및 HW 회귀 검증 |

빌드 및 Offline 검증 완료 후 [hardware.md](hardware.md)의 실물 진단과 실행 절차로 진행한다.
