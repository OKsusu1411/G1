# G1
G1 Low-level control workspace   

## Robot Model
G1 Edu+ 23 dof mode 10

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

`g1_proprioception`은 G1 모드 10의 골반 IMU, 모터, 게임패드와 별도 몸통 IMU를 Unitree SDK2로 읽고 10 Hz로 CSV에 기록합니다. 수신 전용이며 `rt/lowcmd`를 발행하지 않습니다.

### Jetson에서 빌드 및 실행

대상 환경은 Jetson Orin NX의 g++ 9.4.0과 CMake 3.16.3입니다. 다른 호스트에서 만든 빌드 디렉터리는 컴파일러, 아키텍처, SDK2 라이브러리 경로가 캐시에 남아 있으므로 재사용하지 않습니다. Jetson에서는 새 `build-jetson` 디렉터리를 사용합니다.

1. SDK2 체크아웃을 찾습니다. 기본 경로는 저장소 옆의 `../unitree_sdk2`입니다.

```bash
ls ../unitree_sdk2/include/unitree/robot/channel/channel_subscriber.hpp
# If the file is missing, search for the checkout.
find ~ -maxdepth 3 -type d -name unitree_sdk2
```

2. 빌드합니다. SDK2가 기본 경로에 없으면 찾은 경로를 `-DUNITREE_SDK2_DIR`에 지정합니다.

```bash
cmake -S . -B build-jetson -DCMAKE_BUILD_TYPE=Release
# Or: cmake -S . -B build-jetson -DCMAKE_BUILD_TYPE=Release -DUNITREE_SDK2_DIR=/path/to/unitree_sdk2
cmake --build build-jetson --target g1_proprioception -j2
```

3. Cyclone DDS 라이브러리를 확인합니다. 실행할 때와 같은 셸에서 확인합니다.

```bash
ldd build-jetson/g1_proprioception | grep -E 'libddsc(xx)?\.so'
```

`libddsc.so.0`과 `libddscxx.so.0`이 모두 같은 SDK2 체크아웃의 `thirdparty/lib/aarch64/`에서 로드되어야 합니다. ROS 2 Foxy 환경을 불러온 셸에서는 `LD_LIBRARY_PATH`에 다른 Cyclone DDS가 있을 수 있습니다. 두 라이브러리의 경로가 다르거나 `not found`가 나오면 실행하지 말고 `-DUNITREE_SDK2_DIR`와 `build-jetson`을 다시 확인합니다.

4. DDS 인터페이스를 하나 골라 실행합니다. 첫 인자는 네트워크 인터페이스 이름, 두 번째 인자는 새 CSV 파일 경로입니다. 기존 파일은 덮어쓰지 않으며, 같은 경로가 있으면 실행이 실패합니다. 로거는 DDS 도메인 `0`에서 `rt/lowstate`와 `rt/secondary_imu`를 구독합니다. 먼저 `ip -br addr`로 인터페이스와 주소를 확인합니다.

- **루프백 `lo` (`127.0.0.1`)**. 같은 Jetson에서 로컬 브리지나 시뮬레이터가 `lo`를 통해 DDS 도메인 `0`의 `rt/lowstate`를 발행할 때 사용합니다.

  ```bash
  ./build-jetson/g1_proprioception lo g1_loopback.csv
  ```

- **로봇 내부망 인터페이스**. 로컬 브리지 없이 G1의 별도 내부 제어 PC에서 데이터를 받으려면 내부망 주소를 가진 인터페이스를 지정합니다. `eth0`는 실제 인터페이스 이름으로 바꿉니다. [Unitree DDS 네트워크 안내](https://github.com/unitreerobotics/xr_teleoperate/wiki/CycloneDDS-and-UnitreeSDK-%28en%29)

  ```bash
  ./build-jetson/g1_proprioception eth0 g1_robot.csv
  ```

기록을 마치려면 `Ctrl+C`를 누릅니다. 로거는 완성된 각 행을 쓴 직후 `fflush`합니다. 행을 쓰는 도중 중단되면 마지막 행이 일부만 남을 수 있으므로, 분석 전에 마지막 행의 열 수가 헤더와 같은지(626개) 확인합니다. 첫 줄에 헤더가 있으며, 새 `LowState_`가 들어온 주기에만 데이터 행이 추가됩니다. 수신이 없으면 오류 없이 헤더만 남은 채 대기하므로, 데이터 행이 늘지 않으면 인터페이스와 발행 측을 확인합니다. 몸통 IMU는 최근에 받은 값을 기록하며, 첫 수신 전에는 `torso_imu_*` 열을 비웁니다.

`motor_0_*`부터 `motor_34_*`까지는 SDK의 원시 모터 슬롯입니다. 23개 관절을 사용할 때는 `0–12`, `15–19`, `22–26` 슬롯을 선택합니다. `mode_pr`은 발목 좌표 표현을, `wireless_remote_*`와 `gamepad_*`는 게임패드 원시 바이트와 해석한 버튼·축을 보여줍니다. 구현과 검증 결과는 [consult.md](consult.md)에 정리했습니다.
