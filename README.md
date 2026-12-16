# G1
G1 Low-level control workspace   

## Robot Model
G1 Edu+ 23 dof mode 4 (`g1_23dof_rev_1_0`)

## PC model
|What     |Version     |
| --- | --- |
|Jetson     |Jetson Orin NX Dev kit     |
|Ubuntu     |20.04     |
|Kernel     |`Linux g1-jetson 5.10.104-tegra #1 SMP PREEMPT Sun Mar 19 07:55:28 PDT 2023 aarch64 aarch64 aarch64 GNU/Linux`     |
|CUDA     |11.4     |
|Python     |3.8.10     |
|g++     |9.4.0     |
|CMake     |3.16.3     |
|ROS     |ROS2 Foxy     |

## G1 23자유도 관측 수집

`g1_control`은 Unitree SDK2로 골반 IMU, 35개 원시 모터 슬롯, 게임패드와 별도 몸통 IMU를 읽고 10 Hz로 CSV에 기록합니다. 수신 전용이며 `rt/lowcmd`를 발행하지 않습니다.

### 기체 모드와 관절공간 출력

- 기록한 두 CSV([패드](g1_robot_move_pad.csv), [휴대폰](g1_robot_move_phone.csv))의 모든 행에서 `mode_machine=4`, `mode_pr=0`(PR)이 관측됐습니다. 판정 근거는 [consult.md](consult.md)에 정리했습니다.
- 로거는 `mode_machine`을 거르지 않고 수신한 값을 그대로 기록합니다. CSV의 626개 열은 호스트 샘플 시각, 원시 `LowState_` 필드, 해석한 게임패드 값과 몸통 IMU이며, 관절공간 변환 결과는 들어가지 않습니다.
- 코드에서는 `g1::Io::get_joint_state()`가 `q[23]`(rad)와 `dq[23]`(rad/s)를 제공합니다. 순서는 SDK 슬롯 `0–12`, `15–19`, `22–26`이며, PR 모드에서 왼쪽 발목 `4·5`와 오른쪽 발목 `10·11`은 pitch·roll입니다. 최근 소비한 `LowState_`가 `mode_machine=4`, `mode_pr=0`이고 23개 `q/dq`가 모두 유한할 때만 값을 반환하고, 그 외에는 `nullptr`를 반환합니다. 새 프레임 여부는 `update()`의 반환값으로 판단합니다.

### Jetson 빌드

**준비 사항**

- Jetson Orin NX의 g++ 9.4.0과 CMake 3.16.3을 기준으로 합니다.
- aarch64용 Unitree SDK2 라이브러리가 포함된 체크아웃과 `libyaml-cpp-dev`가 필요합니다. SDK2 기본 경로는 `/home/unitree/Repos/unitree_sdk2`입니다. `lib/aarch64/libunitree_sdk2.a`와 `thirdparty/lib/aarch64/`의 Cyclone DDS 라이브러리를 사용합니다.
- 빌드 디렉터리에는 컴파일러, 아키텍처, SDK2 경로가 캐시로 남습니다. 호스트나 컴파일러를 바꾸면 `build-jetson`을 재사용하지 말고 새 빌드 디렉터리를 사용합니다.

**빌드 명령**

저장소 루트에서 실행합니다.

```bash
cmake -S . -B build-jetson -DCMAKE_BUILD_TYPE=Release
cmake --build build-jetson -j2
```

- 첫 명령(구성)은 `build-jetson` 디렉터리를 만들고 SDK2 헤더를 확인한 뒤, 현재 아키텍처의 SDK2 정적 라이브러리와 Cyclone DDS 라이브러리를 연결 대상으로 설정합니다. SDK2를 찾지 못하면 `Set UNITREE_SDK2_DIR to a Unitree SDK2 checkout` 오류로 멈춥니다.
- 둘째 명령(빌드)은 `logger.cpp`와 `io.cpp`를 C++17로 컴파일하고 링크합니다. SDK2 예제는 빌드하지 않습니다.
- 실행 파일은 `build-jetson/g1_control`에 생성됩니다.

SDK2가 기본 경로에 없으면 구성 명령에 절대 경로를 지정합니다.

```bash
cmake -S . -B build-jetson -DCMAKE_BUILD_TYPE=Release -DUNITREE_SDK2_DIR=/absolute/path/to/unitree_sdk2
```

**다시 빌드하기**

소스를 수정한 뒤에는 `cmake --build build-jetson -j2`만 다시 실행하면 바뀐 파일만 다시 컴파일합니다. `CMakeLists.txt`가 바뀌면 빌드 명령이 구성을 자동으로 다시 실행합니다. SDK2 경로를 바꿀 때는 위의 `-DUNITREE_SDK2_DIR` 구성 명령을 다시 실행합니다.

### 실행

로거는 [설정 파일](config/g1_23dof_cfg.yaml)의 다음 두 값을 읽습니다.

```yaml
network: lo
log_csv_path: g1_log.csv
```

`network`는 SDK2에 전달할 인터페이스 이름입니다. `127.0.0.1` 루프백 인터페이스의 이름은 `lo`입니다. Jetson의 로컬 브리지가 루프백에서 DDS 도메인 `0`의 `rt/lowstate`를 발행할 때 사용합니다. G1의 별도 제어 PC에서 직접 받는 환경에서는 `ip -br addr`로 내부망 인터페이스의 이름을 확인한 뒤 설정합니다. [Unitree DDS 네트워크 안내](https://github.com/unitreerobotics/xr_teleoperate/wiki/CycloneDDS-and-UnitreeSDK-%28en%29)

`log_csv_path`는 새 CSV 파일의 경로입니다. 상대 경로는 실행 위치를 기준으로 하므로 저장소 루트에서 아래 명령을 실행합니다. 기존 경로가 있으면 새 파일명을 지정합니다.

```bash
./build-jetson/g1_control
```

기록을 마치려면 `Ctrl+C`를 누릅니다. 로거는 완성된 각 행을 쓴 직후 `fflush`합니다. 행을 쓰는 도중 중단되면 마지막 행이 일부만 남을 수 있으므로, 분석 전에 마지막 행의 열 수가 헤더와 같은지(626개) 확인합니다. 새 `LowState_`가 들어온 주기에만 데이터 행이 추가됩니다. 몸통 IMU는 최근에 받은 값을 기록하며, 첫 수신 전에는 `torso_imu_*` 열을 비웁니다.

### 문제 해결

**CSV에 헤더만 있고 행이 늘지 않음.** `rt/lowstate`를 받지 못한 상태입니다. 로거는 오류 없이 계속 대기합니다. 인터페이스 이름, 발행 측이 같은 네트워크와 DDS 도메인 `0`에서 `rt/lowstate`를 발행하는지, 루프백이라면 로컬 브리지가 실행 중인지 확인합니다. 몸통 IMU가 없어도 `rt/lowstate`가 들어오면 행은 기록됩니다.

**Cyclone DDS 라이브러리 확인(선택).** ROS 2 Foxy 환경을 불러온 셸에서는 `LD_LIBRARY_PATH`에 다른 Cyclone DDS가 있을 수 있습니다. 실행 파일은 SDK2의 라이브러리 경로를 우선 사용하도록 링크되지만, 로드 오류나 수신 이상이 있으면 실행할 셸에서 확인합니다.

```bash
ldd build-jetson/g1_control | grep -E 'libddsc(xx)?\.so'
```

`libddsc.so.0`과 `libddscxx.so.0`이 모두 같은 SDK2 체크아웃의 `thirdparty/lib/aarch64/`에서 로드되어야 합니다. 경로가 다르거나 `not found`가 나오면 `-DUNITREE_SDK2_DIR`로 구성 명령을 다시 실행해 SDK2 경로를 확인합니다.

### CSV 열

`motor_0_*`부터 `motor_34_*`까지는 SDK의 원시 모터 슬롯입니다. 23개 관절을 사용할 때는 `0–12`, `15–19`, `22–26` 슬롯을 선택합니다. `mode_pr`은 발목 좌표 표현을, `wireless_remote_*`와 `gamepad_*`는 게임패드 원시 바이트와 해석한 버튼·축을 보여줍니다. 구현과 검증 결과는 [consult.md](consult.md)에 정리했습니다.
