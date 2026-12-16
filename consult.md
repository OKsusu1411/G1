# G1 23자유도 관절공간 전처리 및 실행 보고서

현재 로거 실행 방법과 적용 코드는 [YAML로 로거 실행 설정 관리](#yaml로-로거-실행-설정-관리)에 있습니다.

## 결론

승인된 변경을 적용했습니다. `g1::Io::GetJointState()`는 G1 `mode_machine=4`의 PR 피드백을 관절 위치 `q[23]`와 속도 `dq[23]`로 제공합니다. 빌드는 저장소 루트에서 CMake 구성과 빌드 두 명령으로 진행합니다. [Jetson 빌드 및 실행 안내](README.md#jetson-빌드)

## 관절공간 전처리

패드 로그 113행과 휴대폰 로그 90행은 모두 `mode_machine=4`, `mode_pr=0`입니다. Unitree SDK의 PR 모드에서 왼쪽 발목 슬롯 `4, 5`와 오른쪽 발목 슬롯 `10, 11`은 각각 pitch와 roll을 전달합니다. 전처리기는 이 피드백의 단위와 부호를 유지하며 35개 SDK 슬롯에서 23개 관절을 추립니다. [Unitree 공식 기체 모드 표](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/g1_description/README.md#overview), [SDK2 발목 인덱스 및 PR 모드 예제](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/low_level/g1_ankle_swing_example.cpp)

| 영역 | SDK 슬롯 | 관절공간 인덱스 |
| --- | --- | --- |
| 왼쪽 다리 | `0–5` | `0–5` |
| 오른쪽 다리 | `6–11` | `6–11` |
| 허리 yaw | `12` | `12` |
| 왼쪽 팔 | `15–19` | `13–17` |
| 오른쪽 팔 | `22–26` | `18–22` |

`Update()`가 새 `LowState_`를 받으면 `ReadMotors()` 뒤에 `ReadJointState()`를 실행합니다. 모드와 23개 관절의 값이 유효하면 관절공간 스냅샷을 한 번에 갱신합니다. 처음 호출하거나 모드 4의 PR 이외의 프레임 또는 비유한 `q/dq`를 받은 뒤에는 `GetJointState()`가 `nullptr`를 반환합니다. 호출부는 `Update()==true`로 새 프레임을 구분하고, 반환 포인터는 같은 스레드에서 소비합니다. [상태 구조체](g1_control/lib/g1_23dof/io.hpp#L37), [수신 갱신](g1_control/src/g1_23dof/io.cpp#L71), [관절 접근자](g1_control/src/g1_23dof/io.cpp#L207)

```cpp
void g1::Io::ReadJointState() {
  has_joint_state_ = false;
  if (lowstate_.mode_machine() != kModeMachine23DofRev1 ||
      lowstate_.mode_pr() != kPitchRollMode) {
    return;
  }

  g1::JointState state{};
  for (std::size_t joint = 0; joint < kJointSlots.size(); ++joint) {
    const std::size_t slot = kJointSlots[joint];
    const float q = motors_.q[slot];
    const float dq = motors_.dq[slot];
    if (!std::isfinite(q) || !std::isfinite(dq)) {
      return;
    }
    state.q[joint] = q;
    state.dq[joint] = dq;
  }

  joint_state_ = state;
  has_joint_state_ = true;
}
```

관절공간 출력은 `Io` API에서 읽습니다. `g1_control`은 원시 모터 슬롯, IMU와 게임패드를 626열 CSV로 기록합니다. 현재 명령 발행 함수의 기체 모드 검사값은 `10`입니다. 수신 상태가 `4`인 경우 명령 함수는 `false`를 반환합니다. [CSV 기록](g1_control/src/logger.cpp#L107), [모터 명령 모드 검사](g1_control/src/g1_23dof/io.cpp#L222)

## Jetson 빌드

저장소 루트에서 실행합니다. 기준 환경은 Jetson Orin NX의 g++ 9.4.0과 CMake 3.16.3입니다. 현재 CMake의 SDK2 기본 경로는 `/home/unitree/Repos/unitree_sdk2`입니다. 그 체크아웃의 `lib/aarch64/`에는 SDK2 정적 라이브러리가, `thirdparty/lib/aarch64/`에는 Cyclone DDS 라이브러리가 있습니다. [CMake의 SDK2 경로와 빌드 대상](CMakeLists.txt#L4)

```bash
cmake -S . -B build-jetson -DCMAKE_BUILD_TYPE=Release
cmake --build build-jetson -j2
```

1. 첫 명령은 현재 저장소의 `CMakeLists.txt`를 읽어 `build-jetson`에 컴파일러, 빌드 종류와 SDK2 경로를 기록하고 빌드 규칙을 생성합니다. `Release`는 최적화 빌드 설정입니다. SDK2가 다른 위치에 있으면 이 구성 명령에 `-DUNITREE_SDK2_DIR=/absolute/path/to/unitree_sdk2`를 추가합니다.
2. 둘째 명령은 생성된 규칙으로 `io.cpp`와 `logger.cpp`를 C++17로 컴파일하고 SDK2 및 Cyclone DDS와 링크합니다. `-j2`는 최대 두 작업을 병렬로 실행합니다. 결과 실행 파일은 `build-jetson/g1_control`입니다.
3. 같은 Jetson과 SDK2 경로에서 C++ 소스만 바뀌면 `cmake --build build-jetson -j2`로 증분 빌드합니다. 호스트나 컴파일러가 바뀌면 새 빌드 디렉터리를 사용합니다.

## 변경 전 실행 방식과 기록 확인

이 절은 YAML 적용 전 동작을 기록합니다. 현재 실행 방법은 [아래 변경 내용](#yaml로-로거-실행-설정-관리)을 참고합니다.

### 변경 전 실행 인자

CMake 타깃은 `g1_control`입니다. 필수 위치 인자는 인터페이스 이름과 새 CSV 경로, 두 개입니다. `argc == 3`에는 프로그램 이름 `argv[0]`도 포함됩니다. 인자 개수가 다르면 사용법을 출력하고 종료 코드 `2`를 반환합니다. README의 실행 예시에는 이전 이름 `g1_proprioception`이 남아 있습니다. [CMake 실행 타깃](CMakeLists.txt#L13), [인자 처리](g1_control/src/logger.cpp#L169), [README의 실행 예시](README.md#L67)

| 인자 | 의미 | 예시 |
| --- | --- | --- |
| `argv[1]` | SDK2에 전달하는 DDS 네트워크 인터페이스 이름 | 루프백 `lo`, 로봇 내부망의 실제 인터페이스 이름 `eth0` 등 |
| `argv[2]` | 새로 만들 CSV 경로. 상대 경로는 실행한 디렉터리 기준 | `g1_loopback_001.csv` |

Jetson의 `127.0.0.1` 경로는 `lo`로 지정합니다. 로컬 발행자 또는 브리지가 루프백에서 DDS 도메인 `0`의 `rt/lowstate`를 제공할 때 다음 명령으로 기록합니다. [Unitree DDS 네트워크 구성](https://github.com/unitreerobotics/xr_teleoperate/wiki/CycloneDDS-and-UnitreeSDK-%28en%29)

```bash
./build-jetson/g1_control lo g1_loopback_001.csv
```

- 별도 G1 제어 PC의 DDS를 직접 받는 경우 `ip -br addr`로 확인한 로봇 내부망 인터페이스 이름을 전달합니다.
- 로거는 `fopen(..., "wx")`로 출력 파일을 만듭니다. 같은 경로에 파일이 있으면 기존 데이터를 보존하고 종료 코드 `1`을 반환합니다. [CSV 파일 열기](g1_control/src/logger.cpp#L175)
- 기록은 `Ctrl+C`로 종료합니다. `wc -l g1_loopback_001.csv`에서 헤더 한 줄 이후 데이터 행이 있는지 확인합니다. 한 줄만 있으면 `rt/lowstate` 수신을 기다리는 상태입니다.
- 라이브러리 로드 문제는 같은 실행 셸에서 `ldd build-jetson/g1_control`으로 확인합니다. Jetson에서 `libddsc.so.0`과 `libddscxx.so.0`은 같은 SDK2 체크아웃의 `thirdparty/lib/aarch64/`를 가리켜야 합니다.

### 코드와 빌드에서 지정하는 설정

| 설정 | 현재 값과 위치 |
| --- | --- |
| CSV 기록 주기 | 코드에서 `100 ms`로 지정합니다. 새 `LowState_`가 들어온 주기에 행을 기록합니다. [기록 주기](g1_control/src/logger.cpp#L17), [수집 루프](g1_control/src/logger.cpp#L187) |
| DDS 통신 | 도메인 `0`에서 `rt/lowstate`와 `rt/secondary_imu`를 구독합니다. 몸통 IMU 값은 수신된 경우 CSV에 들어갑니다. [DDS 초기화](g1_control/src/g1_23dof/io.cpp#L34) |
| 로거의 모터 명령 발행 | `Io`의 기본 수신 전용 설정을 사용합니다. [로거의 `Io` 생성](g1_control/src/logger.cpp#L182), [생성자 기본값](g1_control/lib/g1_23dof/io.hpp#L61) |
| `UNITREE_SDK2_DIR` | CMake 구성 단계에서 SDK2 체크아웃 경로를 지정합니다. [CMake 설정](CMakeLists.txt#L4) |

변경 전 타깃을 x86_64에서 다시 빌드해 인자 0개·1개·3개 및 `--help` 단독 입력에서 사용법과 종료 코드 `2`를 확인했습니다. 이미 있는 CSV 경로를 전달했을 때는 파일이 보존되고 종료 코드 `1`이 반환됐습니다.

## 검증 결과

- 기존 Claude 세션에서 승인된 패치를 적용했고 Codex가 패치 일치 여부와 구현을 검수했습니다.
- x86_64의 g++ 13.3.0, CMake 3.28.3, Unitree SDK2 `b7fec60`에서 구성과 기본 빌드를 통과했습니다.
- 두 CSV의 203개 프레임을 모의 DDS로 재생해 23개 관절의 `q/dq`와 원시 슬롯 35개를 비교했습니다. AB·미지원 모드, NaN·Inf 거부와 유효 프레임 수신 후 복구도 확인했습니다.
- 모의 로거 시험에서 몸통 IMU 유무에 관계없이 출력은 626열이었고, 각각 22행을 평균 10.00 Hz로 기록했습니다. 미수신 시 행 생략, `Ctrl+C` 종료, 출력 파일 덮어쓰기 방지를 확인했습니다.

Jetson의 g++ 9.4.0·CMake 3.16.3에서 이번 버전을 빌드하고 실기에서 실행하는 검증은 남아 있습니다.

## YAML로 로거 실행 설정 관리

### 결론

저장소 루트에서 `./build-jetson/g1_control`을 인자 없이 실행하면 `logger.cpp`가 [config/g1_23dof_cfg.yaml](config/g1_23dof_cfg.yaml#L7)의 기존 `network: lo`와 `log_csv_path: g1_log.csv`를 읽습니다. 이 설정에서는 저장소 루트에 `g1_log.csv`가 생성됩니다. 사용자가 편집한 YAML은 승인 범위에서 제외했습니다.

### 로직

1. SDK2의 `ChannelFactory::Init(0, networkInterface)`에서 `0`은 DDS 도메인이고, 두 번째 인자에는 Linux 인터페이스 이름을 전달합니다. Jetson 자체의 `127.0.0.1` 루프백 인터페이스 이름은 `lo`입니다. `lo`에서 데이터를 받으려면 같은 Jetson의 발행자나 브리지가 도메인 `0`의 `rt/lowstate`를 발행해야 합니다. [SDK2 G1 예제](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/low_level/g1_ankle_swing_example.cpp), [Unitree DDS 구성 안내](https://github.com/unitreerobotics/xr_teleoperate/wiki/CycloneDDS-and-UnitreeSDK-%28en%29)
2. 로거는 시작할 때 YAML을 한 번 읽고 두 값이 비어 있지 않은 스칼라인지 확인합니다. 파일이나 키에 문제가 있으면 설정 파일 경로와 원인을 출력하고 코드 `1`로 종료합니다. 위치 인자를 전달하면 사용법을 출력하고 코드 `2`를 반환합니다.
3. `network`는 수신 전용 `g1::Io`에 넘깁니다. `log_csv_path`의 상대 경로는 실행 위치를 기준으로 해석합니다. 기존 파일이 있으면 `fopen(..., "wx")`가 생성을 거부하므로 새 기록에는 YAML에서 새 경로를 지정합니다. CSV 헤더, 10 Hz 수집과 `Ctrl+C` 종료 방식을 유지합니다.

### 파일별 변경 코드

변경 코드는 파일마다 역할과 위치를 설명하고 코드 블록 하나로 제시합니다.

#### `g1_control/src/logger.cpp`

YAML 헤더와 설정 파일 경로를 추가합니다. `ReadSetting()`은 필수 키를 검사합니다. `main()`은 인자 개수를 확인한 뒤 YAML을 읽고, CSV를 열고, SDK2 수신을 시작합니다. [설정 읽기](g1_control/src/logger.cpp#L38), [시작 처리](g1_control/src/logger.cpp#L184)

```diff
--- a/g1_control/src/logger.cpp
+++ b/g1_control/src/logger.cpp
@@ -1,4 +1,6 @@
 #include "io.hpp"
+
+#include <yaml-cpp/yaml.h>

 #include <chrono>
 #include <cstdio>
@@ -14,6 +16,7 @@

 namespace {

+constexpr char kConfigPath[] = "config/g1_23dof_cfg.yaml";
 constexpr std::chrono::milliseconds kLogPeriod(100);
 constexpr const char* kImuColumns[] = {
     "quaternion_w", "quaternion_x", "quaternion_y", "quaternion_z",
@@ -31,6 +34,18 @@
     "a", "b", "x", "y", "up", "right", "down", "left",
 };

+// Read a required non-blank scalar from the logger configuration.
+std::string ReadSetting(const YAML::Node& config, const char* key) {
+  const YAML::Node node = config[key];
+  if (node.IsScalar()) {
+    const std::string value = node.as<std::string>();
+    if (value.find_first_not_of(" \t\r\n") != std::string::npos) {
+      return value;
+    }
+  }
+  throw std::runtime_error(std::string("Expected a non-empty value for ") + key);
+}
+
 // Write and flush one complete CSV line from the application buffer.
 void WriteLine(std::FILE* file, std::ostringstream& line) {
   line << '\n';
@@ -165,23 +180,35 @@

 }  // namespace

-// Open a CSV file and sample new robot data at 10 Hz.
+// Load the logger settings and sample new robot data at 10 Hz.
 int main(int argc, char** argv) {
-  if (argc != 3) {
-    std::fprintf(stderr, "Usage: %s <network-interface> <new-csv-file>\n", argv[0]);
+  if (argc != 1) {
+    std::fprintf(stderr, "Usage: %s\n", argv[0]);
     return 2;
   }

+  // Validate the settings before opening the CSV or starting DDS.
+  std::string network;
+  std::string csv_path;
+  try {
+    const YAML::Node config = YAML::LoadFile(kConfigPath);
+    network = ReadSetting(config, "network");
+    csv_path = ReadSetting(config, "log_csv_path");
+  } catch (const std::exception& error) {
+    std::fprintf(stderr, "%s: %s\n", kConfigPath, error.what());
+    return 1;
+  }
+
   // Create the CSV without overwriting an existing recording.
-  std::FILE* file = std::fopen(argv[2], "wx");
+  std::FILE* file = std::fopen(csv_path.c_str(), "wx");
   if (file == nullptr) {
-    std::perror(argv[2]);
+    std::perror(csv_path.c_str());
     return 1;
   }

   try {
     // Use the default receive-only I/O configuration.
-    g1::Io io(argv[1]);
+    g1::Io io(network.c_str());
     WriteHeader(file);

     // Keep a 100 ms schedule and skip missed cycles after a slow write.
```

#### `CMakeLists.txt`

`libyaml-cpp-dev`가 제공하는 패키지를 찾아 `g1_control`에 연결합니다. CMake 대상 이름 `yaml-cpp::yaml-cpp`와 `yaml-cpp`를 모두 처리합니다. [SDK2 빌드 준비](https://github.com/unitreerobotics/unitree_sdk2#environment-setup) [파일 위치](CMakeLists.txt#L13)

```diff
--- a/CMakeLists.txt
+++ b/CMakeLists.txt
@@ -10,6 +10,8 @@
 set(BUILD_EXAMPLES OFF CACHE BOOL "Build Unitree SDK2 examples")
 add_subdirectory("${UNITREE_SDK2_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/unitree_sdk2" EXCLUDE_FROM_ALL)

+find_package(yaml-cpp CONFIG REQUIRED)
+
 add_executable(g1_control
     g1_control/src/logger.cpp
     g1_control/src/g1_23dof/io.cpp
@@ -20,6 +22,13 @@
 target_compile_features(g1_control PRIVATE cxx_std_17)
 set_target_properties(g1_control PROPERTIES CXX_EXTENSIONS OFF)
 target_link_libraries(g1_control PRIVATE unitree_sdk2)
+if(TARGET yaml-cpp::yaml-cpp)
+    target_link_libraries(g1_control PRIVATE yaml-cpp::yaml-cpp)
+elseif(TARGET yaml-cpp)
+    target_link_libraries(g1_control PRIVATE yaml-cpp)
+else()
+    message(FATAL_ERROR "yaml-cpp package did not export a CMake target")
+endif()

 # ROS 2 may place a different libddsc.so.0 on LD_LIBRARY_PATH. Keep SDK2's
 # C and C++ Cyclone DDS libraries together, including transitive loads.
```

#### `README.md`

현재 타깃 이름과 SDK2 기본 경로를 반영합니다. 실행 절차에 기존 YAML 키, 루프백 인터페이스, 상대 CSV 경로 기준을 설명합니다. [파일 위치](README.md#L60)

```diff
--- a/README.md
+++ b/README.md
@@ -18,7 +18,7 @@

 ## G1 23자유도 관측 수집

-`g1_proprioception`은 Unitree SDK2로 골반 IMU, 35개 원시 모터 슬롯, 게임패드와 별도 몸통 IMU를 읽고 10 Hz로 CSV에 기록합니다. 수신 전용이며 `rt/lowcmd`를 발행하지 않습니다.
+`g1_control`은 Unitree SDK2로 골반 IMU, 35개 원시 모터 슬롯, 게임패드와 별도 몸통 IMU를 읽고 10 Hz로 CSV에 기록합니다. 수신 전용이며 `rt/lowcmd`를 발행하지 않습니다.

 ### 기체 모드와 관절공간 출력

@@ -31,7 +31,7 @@
 **준비 사항**

 - Jetson Orin NX의 g++ 9.4.0과 CMake 3.16.3을 기준으로 합니다.
-- aarch64용 Unitree SDK2 체크아웃이 필요합니다. 기본 경로는 저장소 옆의 `../unitree_sdk2`이며, `lib/aarch64/libunitree_sdk2.a`와 `thirdparty/lib/aarch64/`의 Cyclone DDS 라이브러리를 사용합니다.
+- aarch64용 Unitree SDK2 라이브러리가 포함된 체크아웃과 `libyaml-cpp-dev`가 필요합니다. SDK2 기본 경로는 `/home/unitree/Repos/unitree_sdk2`입니다. `lib/aarch64/libunitree_sdk2.a`와 `thirdparty/lib/aarch64/`의 Cyclone DDS 라이브러리를 사용합니다.
 - 빌드 디렉터리에는 컴파일러, 아키텍처, SDK2 경로가 캐시로 남습니다. 호스트나 컴파일러를 바꾸면 `build-jetson`을 재사용하지 말고 새 빌드 디렉터리를 사용합니다.

 **빌드 명령**
@@ -45,7 +45,7 @@

 - 첫 명령(구성)은 `build-jetson` 디렉터리를 만들고 SDK2 헤더를 확인한 뒤, 현재 아키텍처의 SDK2 정적 라이브러리와 Cyclone DDS 라이브러리를 연결 대상으로 설정합니다. SDK2를 찾지 못하면 `Set UNITREE_SDK2_DIR to a Unitree SDK2 checkout` 오류로 멈춥니다.
 - 둘째 명령(빌드)은 `logger.cpp`와 `io.cpp`를 C++17로 컴파일하고 링크합니다. SDK2 예제는 빌드하지 않습니다.
-- 실행 파일은 `build-jetson/g1_proprioception`에 생성됩니다.
+- 실행 파일은 `build-jetson/g1_control`에 생성됩니다.

 SDK2가 기본 경로에 없으면 구성 명령에 절대 경로를 지정합니다.

@@ -59,19 +59,20 @@

 ### 실행

-첫 인자는 DDS 네트워크 인터페이스, 두 번째 인자는 새로 만들 CSV 경로입니다. 기존 파일은 덮어쓰지 않으며, 같은 경로가 있으면 실행이 바로 실패합니다. 아래 예시의 파일 이름은 샘플이므로 실행할 때마다 새 이름으로 바꿉니다. 로거는 DDS 도메인 `0`에서 `rt/lowstate`를 구독하고, 몸통 IMU `rt/secondary_imu`는 들어오는 경우에만 기록합니다. 먼저 `ip -br addr`로 인터페이스 이름과 주소를 확인합니다.
+로거는 [설정 파일](config/g1_23dof_cfg.yaml)의 다음 두 값을 읽습니다.

-- **루프백 `lo`**. 같은 Jetson에서 로컬 브리지나 시뮬레이터가 DDS 도메인 `0`으로 `rt/lowstate`(선택적으로 `rt/secondary_imu`)를 발행할 때 사용합니다.
+```yaml
+network: lo
+log_csv_path: g1_log.csv
+```

-  ```bash
-  ./build-jetson/g1_proprioception lo g1_loopback_001.csv
-  ```
+`network`는 SDK2에 전달할 인터페이스 이름입니다. `127.0.0.1` 루프백 인터페이스의 이름은 `lo`입니다. Jetson의 로컬 브리지가 루프백에서 DDS 도메인 `0`의 `rt/lowstate`를 발행할 때 사용합니다. G1의 별도 제어 PC에서 직접 받는 환경에서는 `ip -br addr`로 내부망 인터페이스의 이름을 확인한 뒤 설정합니다. [Unitree DDS 네트워크 안내](https://github.com/unitreerobotics/xr_teleoperate/wiki/CycloneDDS-and-UnitreeSDK-%28en%29)

-- **로봇 내부망 인터페이스**. 로컬 브리지가 없으면 G1 내부망 주소를 가진 인터페이스를 지정합니다. Unitree 기본 내부망은 보통 `192.168.123.x`입니다. `eth0`는 `ip -br addr`에서 확인한 실제 이름으로 바꿉니다. [Unitree DDS 네트워크 안내](https://github.com/unitreerobotics/xr_teleoperate/wiki/CycloneDDS-and-UnitreeSDK-%28en%29)
+`log_csv_path`는 새 CSV 파일의 경로입니다. 상대 경로는 실행 위치를 기준으로 하므로 저장소 루트에서 아래 명령을 실행합니다. 기존 경로가 있으면 새 파일명을 지정합니다.

-  ```bash
-  ./build-jetson/g1_proprioception eth0 g1_robot_001.csv
-  ```
+```bash
+./build-jetson/g1_control
+```

 기록을 마치려면 `Ctrl+C`를 누릅니다. 로거는 완성된 각 행을 쓴 직후 `fflush`합니다. 행을 쓰는 도중 중단되면 마지막 행이 일부만 남을 수 있으므로, 분석 전에 마지막 행의 열 수가 헤더와 같은지(626개) 확인합니다. 새 `LowState_`가 들어온 주기에만 데이터 행이 추가됩니다. 몸통 IMU는 최근에 받은 값을 기록하며, 첫 수신 전에는 `torso_imu_*` 열을 비웁니다.

@@ -82,7 +83,7 @@
 **Cyclone DDS 라이브러리 확인(선택).** ROS 2 Foxy 환경을 불러온 셸에서는 `LD_LIBRARY_PATH`에 다른 Cyclone DDS가 있을 수 있습니다. 실행 파일은 SDK2의 라이브러리 경로를 우선 사용하도록 링크되지만, 로드 오류나 수신 이상이 있으면 실행할 셸에서 확인합니다.

 ```bash
-ldd build-jetson/g1_proprioception | grep -E 'libddsc(xx)?\.so'
+ldd build-jetson/g1_control | grep -E 'libddsc(xx)?\.so'
 ```

 `libddsc.so.0`과 `libddscxx.so.0`이 모두 같은 SDK2 체크아웃의 `thirdparty/lib/aarch64/`에서 로드되어야 합니다. 경로가 다르거나 `not found`가 나오면 `-DUNITREE_SDK2_DIR`로 구성 명령을 다시 실행해 SDK2 경로를 확인합니다.
```

### 검증

- 세 파일에 문서의 패치를 적용했습니다. 적용 전후 실제 YAML의 SHA-256이 일치했습니다. 현재 YAML에는 `network: lo`, `log_csv_path: g1_log.csv`가 있고 관절 관련 목록 네 개는 각각 23개입니다.
- x86_64 호스트의 g++ 13.3.0, CMake 3.28.3, yaml-cpp 0.8, SDK2 `b7fec60`에서 별도 빌드 디렉터리로 구성과 빌드를 통과했습니다.
- 실제 YAML의 복사본과 루프백 DDS 모의 발행으로 인자 없이 `g1_log.csv`를 생성했습니다. 헤더와 데이터 행은 626열이었고, 22개 행을 평균 10.00 Hz로 기록했습니다. 몸통 IMU 기록, 새 프레임이 없을 때 행 생략, `Ctrl+C` 종료를 확인했습니다.
- 추가 인자, YAML 파일 누락·구문 오류, 필수 설정의 누락·빈 값·잘못된 자료형을 거부했습니다. CSV가 이미 있으면 오류를 반환하고 기존 파일을 보존했습니다.

Jetson의 g++ 9.4.0·CMake 3.16.3 빌드와 로봇의 실제 DDS 수신은 검증하지 못했습니다.
