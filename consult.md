# G1 23자유도 I/O와 10 Hz CSV 로거 적용 보고서

## 결론

승인에 따라 `reader.hpp`와 `reader.cpp`를 `io.hpp`와 `io.cpp`로 옮기고 클래스를 `g1::Io`로 바꿨습니다. `Io`는 골반·몸통 IMU와 모터·게임패드 상태를 읽고, 명시적으로 활성화한 호출부에는 모터 명령을 한 번 발행하는 함수를 제공합니다. `logger.cpp`는 기본 수신 설정으로 `Io`를 사용해 10 Hz로 CSV를 기록합니다. 기록은 `Ctrl+C`로 종료합니다.

적용 전 `CMakeLists.txt`는 이동 전 소스 경로를 가리켰고, 기존 `reader.cpp`의 CSV 함수 밖에는 `return`이 남아 있었습니다. 새 경로를 빌드에 연결하고 CSV 처리를 `logger.cpp`로 옮겼습니다.

## 로직

1. `Io`는 DDS 도메인 `0`에서 `rt/lowstate`의 `LowState_`와 `rt/secondary_imu`의 `IMUState_`를 구독합니다. 이름 있는 멤버 콜백을 `std::bind`로 연결합니다. 골반 IMU는 `LowState_`에 포함되고, 몸통 IMU는 별도 메시지로 도착합니다. [Unitree SDK2 G1 저수준 예제](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/low_level/g1_ankle_swing_example.cpp)
2. 콜백은 토픽별 마지막 수신값을 뮤텍스로 보호합니다. `Update()`는 보관된 몸통 IMU가 새로 들어오면 먼저 복사하고, 새 `LowState_`가 있으면 모터와 게임패드 필드를 분리한 뒤 `true`를 반환합니다. `GetTorsoImu()`는 첫 몸통 샘플 전에는 `nullptr`를, 받은 뒤에는 `IMUState_`와 호스트 수신 시각을 담은 객체의 `const*`를 반환합니다. 반환된 참조와 포인터는 `Io`가 소유하며, `Update()`와 접근자 및 발행 함수는 한 소비 스레드에서 사용합니다.
3. 골반 IMU의 쿼터니언·자이로·가속도·RPY와 모터의 `q`, `dq`, `ddq`, `tau_est`는 `const&`로 반환합니다. 나머지 모터 필드도 `GetMotors()`에서 확인합니다. 실제 23개 관절에 해당하는 SDK 인덱스는 `0–12`, `15–19`, `22–26`입니다. 게임패드는 기존 `gamepad.hpp`의 패킷 구조에 맞춰 16개 버튼과 5개 축을 해석하고, CSV에는 해석 전 원시 바이트도 함께 기록합니다. [Unitree LowState 정의](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/idl/hg/LowState_.hpp), [Unitree 게임패드 패킷 정의](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/low_level/gamepad.hpp)
4. `WriteMotorCommand()`는 생성자에서 발행을 켠 경우에만 `rt/lowcmd`로 한 프레임을 발행합니다. 호출부가 SDK 슬롯별 명령과 `mode_pr`을 채웁니다. 제안 기준은 수신 모드 `10`과 마지막 `LowState_` 수신 후 `100 ms` 이내입니다. 미사용 슬롯 활성화, 지원 범위 밖의 모터 모드, 활성 슬롯의 비유한 값은 거부합니다. SDK CRC 함수를 사용하며, 반환값은 SDK에 쓰기를 요청한 결과입니다. 제어권 확보와 실제 자세·이득·토크 한계는 제어 호출부의 책임입니다. [SDK2 G1 명령 발행 예제](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/low_level/g1_ankle_swing_example.cpp), [SDK2 CRC 구현](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/dds_wrapper/common/crc.h)
5. 로거는 100 ms마다 `Update()`를 호출하고 새 `LowState_`가 있을 때만 한 행을 씁니다. 몸통 IMU는 행을 만들 때의 최신값과 수신 시각을 덧붙이며, 첫 수신 전에는 해당 15개 열을 비웁니다. `host_sample_monotonic_ns`는 CSV 샘플 시각이고 `torso_imu_received_monotonic_ns`는 별도 IMU 수신 시각입니다. 각 줄을 쓴 뒤 버퍼를 비웁니다.

| CSV 열 그룹 | 열 수 | 구성 |
| --- | ---: | --- |
| 수집 시각과 헤더 필드 | 6 | 호스트 단조시계, 버전 2개, `mode_pr`, `mode_machine`, `tick` |
| 골반 IMU | 14 | 쿼터니언 4개, 자이로 3개, 가속도 3개, RPY 3개, 온도 |
| 모터 | 525 | SDK 슬롯 35개마다 모드, 위치, 속도, 가속도, 추정 토크, 온도 2개, 전압, 센서 2개, 상태 코드, 예약값 4개 |
| 원시 부가 필드 | 45 | `wireless_remote` 40개, `reserve` 4개, `crc` |
| 해석한 게임패드 | 21 | 버튼 16개, 축 5개 |
| 몸통 IMU | 15 | 호스트 수신 시각, 쿼터니언 4개, 자이로 3개, 가속도 3개, RPY 3개, 온도 |
| 합계 | **626** | 헤더와 각 데이터 행의 열 수 |

## 코드

### `g1_control/lib/g1_23dof/reader.hpp` 1–25행을 `g1_control/lib/g1_23dof/io.hpp`로 이동 및 교체

기존 `READER`, `GAMEPAD`와 같은 형식으로 `#ifndef IO`와 `#define IO`를 씁니다. 몸통 IMU 스냅샷과 모터 발행 인터페이스를 추가합니다.

```cpp
#ifndef IO
#define IO

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>

#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

namespace g1 {

constexpr std::size_t kMotorSlots = 35;
constexpr std::size_t kGamepadButtons = 16;

// Store each motor field in SDK slot order.
struct MotorData {
  std::array<std::uint8_t, kMotorSlots> mode{};
  std::array<float, kMotorSlots> q{};
  std::array<float, kMotorSlots> dq{};
  std::array<float, kMotorSlots> ddq{};
  std::array<float, kMotorSlots> tau_est{};
  std::array<std::array<std::int16_t, 2>, kMotorSlots> temperature{};
  std::array<float, kMotorSlots> voltage{};
  std::array<std::array<std::uint32_t, 2>, kMotorSlots> sensor{};
  std::array<std::uint32_t, kMotorSlots> state{};
  std::array<std::array<std::uint32_t, 4>, kMotorSlots> reserve{};
};

// Store the raw buttons and axes decoded from LowState.
struct GamepadData {
  std::array<bool, kGamepadButtons> buttons{};
  float lx = 0.0F;
  float rx = 0.0F;
  float ry = 0.0F;
  float l2 = 0.0F;
  float ly = 0.0F;
};

// Store a torso IMU sample and its local receive time.
struct TorsoImuData {
  unitree_hg::msg::dds_::IMUState_ imu{};
  std::chrono::steady_clock::time_point received{};
};

// Read robot state and optionally publish low-level motor commands.
class Io {
 public:
  explicit Io(const char* network_interface, bool enable_motor_commands = false);

  // Refresh received data and report whether a new LowState was read.
  bool Update();

  // Read the snapshot fields on the same thread that calls Update.
  const unitree_hg::msg::dds_::LowState_& GetLowState() const;
  const std::array<float, 4>& GetQuaternion() const;
  const std::array<float, 3>& GetGyroscope() const;
  const std::array<float, 3>& GetAccelerometer() const;
  const std::array<float, 3>& GetRpy() const;
  const g1::MotorData& GetMotors() const;
  const std::array<float, g1::kMotorSlots>& GetQ() const;
  const std::array<float, g1::kMotorSlots>& GetDq() const;
  const std::array<float, g1::kMotorSlots>& GetDdq() const;
  const std::array<float, g1::kMotorSlots>& GetTauEst() const;
  const g1::GamepadData& GetGamepad() const;
  const g1::TorsoImuData* GetTorsoImu() const;

  // Publish one caller-supplied command when command output is enabled.
  bool WriteMotorCommand(const unitree_hg::msg::dds_::LowCmd_& command);

 private:
  void ReceiveLowState(const void* message);
  void ReceiveTorsoImu(const void* message);
  void ReadMotors();
  void ReadGamepad();

  // Protect messages shared with the DDS callbacks.
  std::mutex receive_mutex_;
  unitree_hg::msg::dds_::LowState_ latest_lowstate_{};
  std::chrono::steady_clock::time_point latest_lowstate_received_{};
  g1::TorsoImuData latest_torso_imu_{};
  bool has_new_lowstate_ = false;
  bool has_new_torso_imu_ = false;

  // Keep the consumer snapshots independent of subsequent DDS callbacks.
  unitree_hg::msg::dds_::LowState_ lowstate_{};
  g1::MotorData motors_{};
  g1::GamepadData gamepad_{};
  g1::TorsoImuData torso_imu_{};
  bool has_torso_imu_ = false;

  // Open the command publisher only for a control caller.
  const bool motor_commands_enabled_;
  unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_> lowcmd_publisher_;

  // Destroy the subscribers before the state used by their callbacks.
  unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_> lowstate_subscriber_;
  unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::IMUState_> torso_imu_subscriber_;
};

}  // namespace g1

#endif  // IO
```

### `g1_control/src/g1_23dof/reader.cpp` 1–119행을 `g1_control/src/g1_23dof/io.cpp`로 이동 및 교체

두 토픽의 콜백과 스냅샷 복사를 처리합니다. 모터 발행부는 입력 명령을 별도 패킷에 채워 유효 슬롯과 CRC를 처리합니다. 호출부가 별도로 제어권을 확보한 상태에서 사용하는 단발성 DDS 쓰기입니다.

```cpp
#include "io.hpp"
#include "gamepad.hpp"

#include <unitree/dds_wrapper/common/crc.h>

#include <cmath>
#include <cstring>
#include <functional>

namespace {

constexpr std::uint8_t kModeMachine = 10;
constexpr std::chrono::milliseconds kMaxCommandStateAge(100);

// Check the packet layout used by the existing gamepad header.
static_assert(sizeof(xRockerBtnDataStruct) == 40, "Expected a 40-byte remote packet");
static_assert(sizeof(float) == 4, "Expected 32-bit gamepad axes");

}  // namespace

// Open the state subscribers and optionally the motor command publisher.
g1::Io::Io(const char* network_interface, bool enable_motor_commands)
    : motor_commands_enabled_(enable_motor_commands),
      lowcmd_publisher_("rt/lowcmd"),
      lowstate_subscriber_("rt/lowstate"),
      torso_imu_subscriber_("rt/secondary_imu") {
  unitree::robot::ChannelFactory::Instance()->Init(0, network_interface);
  lowstate_subscriber_.InitChannel(
      std::bind(&g1::Io::ReceiveLowState, this, std::placeholders::_1));
  torso_imu_subscriber_.InitChannel(
      std::bind(&g1::Io::ReceiveTorsoImu, this, std::placeholders::_1));
  if (motor_commands_enabled_) {
    lowcmd_publisher_.InitChannel();
  }
}

// Save the latest DDS message before the callback returns.
void g1::Io::ReceiveLowState(const void* message) {
  const unitree_hg::msg::dds_::LowState_& state =
      *static_cast<const unitree_hg::msg::dds_::LowState_*>(message);
  std::lock_guard<std::mutex> lock(receive_mutex_);
  latest_lowstate_ = state;
  latest_lowstate_received_ = std::chrono::steady_clock::now();
  has_new_lowstate_ = true;
}

// Save the standalone torso IMU and its receive time.
void g1::Io::ReceiveTorsoImu(const void* message) {
  const unitree_hg::msg::dds_::IMUState_& imu =
      *static_cast<const unitree_hg::msg::dds_::IMUState_*>(message);
  std::lock_guard<std::mutex> lock(receive_mutex_);
  latest_torso_imu_.imu = imu;
  latest_torso_imu_.received = std::chrono::steady_clock::now();
  has_new_torso_imu_ = true;
}

// Refresh the latest snapshots and extract motor and gamepad data.
bool g1::Io::Update() {
  {
    std::lock_guard<std::mutex> lock(receive_mutex_);
    if (has_new_torso_imu_) {
      torso_imu_ = latest_torso_imu_;
      has_torso_imu_ = true;
      has_new_torso_imu_ = false;
    }
    if (!has_new_lowstate_) {
      return false;
    }
    lowstate_ = latest_lowstate_;
    has_new_lowstate_ = false;
  }

  // Extract fields after releasing the callback mutex.
  ReadMotors();
  ReadGamepad();
  return true;
}

// Separate each motor field into an array indexed by SDK slot.
void g1::Io::ReadMotors() {
  const std::array<unitree_hg::msg::dds_::MotorState_, g1::kMotorSlots>& raw_motors =
      lowstate_.motor_state();
  for (std::size_t index = 0; index < raw_motors.size(); ++index) {
    const unitree_hg::msg::dds_::MotorState_& motor = raw_motors[index];
    motors_.mode[index] = motor.mode();
    motors_.q[index] = motor.q();
    motors_.dq[index] = motor.dq();
    motors_.ddq[index] = motor.ddq();
    motors_.tau_est[index] = motor.tau_est();
    motors_.temperature[index] = motor.temperature();
    motors_.voltage[index] = motor.vol();
    motors_.sensor[index] = motor.sensor();
    motors_.state[index] = motor.motorstate();
    motors_.reserve[index] = motor.reserve();
  }
}

// Decode raw gamepad buttons and axes from the snapshot.
void g1::Io::ReadGamepad() {
  const std::array<std::uint8_t, 40>& bytes = lowstate_.wireless_remote();
  const std::size_t buttons_offset = offsetof(xRockerBtnDataStruct, btn);
  const unsigned int buttons = static_cast<unsigned int>(bytes[buttons_offset]) |
      (static_cast<unsigned int>(bytes[buttons_offset + 1]) << 8);

  // Decode the 16 buttons in protocol bit order.
  for (std::size_t index = 0; index < gamepad_.buttons.size(); ++index) {
    gamepad_.buttons[index] = (buttons & (1U << index)) != 0;
  }

  // Copy the raw float bytes using the offsets in the existing packet layout.
  std::memcpy(&gamepad_.lx, bytes.data() + offsetof(xRockerBtnDataStruct, lx), sizeof(gamepad_.lx));
  std::memcpy(&gamepad_.rx, bytes.data() + offsetof(xRockerBtnDataStruct, rx), sizeof(gamepad_.rx));
  std::memcpy(&gamepad_.ry, bytes.data() + offsetof(xRockerBtnDataStruct, ry), sizeof(gamepad_.ry));
  std::memcpy(&gamepad_.l2, bytes.data() + offsetof(xRockerBtnDataStruct, L2), sizeof(gamepad_.l2));
  std::memcpy(&gamepad_.ly, bytes.data() + offsetof(xRockerBtnDataStruct, ly), sizeof(gamepad_.ly));
}

// Return the complete LowState snapshot.
const unitree_hg::msg::dds_::LowState_& g1::Io::GetLowState() const {
  return lowstate_;
}

// Return the pelvis IMU quaternion in w, x, y, z order.
const std::array<float, 4>& g1::Io::GetQuaternion() const {
  return lowstate_.imu_state().quaternion();
}

// Return the pelvis IMU angular velocity in radians per second.
const std::array<float, 3>& g1::Io::GetGyroscope() const {
  return lowstate_.imu_state().gyroscope();
}

// Return the pelvis IMU acceleration in meters per second squared.
const std::array<float, 3>& g1::Io::GetAccelerometer() const {
  return lowstate_.imu_state().accelerometer();
}

// Return the pelvis IMU roll, pitch and yaw in radians.
const std::array<float, 3>& g1::Io::GetRpy() const {
  return lowstate_.imu_state().rpy();
}

// Return the separated motor fields.
const g1::MotorData& g1::Io::GetMotors() const {
  return motors_;
}

// Return joint position for every SDK motor slot.
const std::array<float, g1::kMotorSlots>& g1::Io::GetQ() const {
  return motors_.q;
}

// Return joint velocity for every SDK motor slot.
const std::array<float, g1::kMotorSlots>& g1::Io::GetDq() const {
  return motors_.dq;
}

// Return joint acceleration for every SDK motor slot.
const std::array<float, g1::kMotorSlots>& g1::Io::GetDdq() const {
  return motors_.ddq;
}

// Return estimated torque for every SDK motor slot.
const std::array<float, g1::kMotorSlots>& g1::Io::GetTauEst() const {
  return motors_.tau_est;
}

// Return the raw gamepad fields from the same LowState snapshot.
const g1::GamepadData& g1::Io::GetGamepad() const {
  return gamepad_;
}

// Return the torso IMU snapshot once its first sample has arrived.
const g1::TorsoImuData* g1::Io::GetTorsoImu() const {
  return has_torso_imu_ ? &torso_imu_ : nullptr;
}

// Publish one validated G1 mode-10 command with the SDK CRC.
bool g1::Io::WriteMotorCommand(const unitree_hg::msg::dds_::LowCmd_& command) {
  if (!motor_commands_enabled_ || command.mode_machine() != kModeMachine ||
      command.mode_pr() > 1) {
    return false;
  }

  // Fill only the command fields for active G1 23DOF slots.
  unitree_hg::msg::dds_::LowCmd_ packet{};
  packet.mode_machine() = kModeMachine;
  packet.mode_pr() = command.mode_pr();
  for (std::size_t index = 0; index < g1::kMotorSlots; ++index) {
    const unitree_hg::msg::dds_::MotorCmd_& input = command.motor_cmd()[index];
    if (input.mode() == 0) {
      continue;
    }
    const bool active_slot = index <= 12 || (index >= 15 && index <= 19) ||
                             (index >= 22 && index <= 26);
    if (!active_slot || input.mode() != 1 || !std::isfinite(input.q()) ||
        !std::isfinite(input.dq()) || !std::isfinite(input.tau()) ||
        !std::isfinite(input.kp()) || !std::isfinite(input.kd())) {
      return false;
    }

    unitree_hg::msg::dds_::MotorCmd_& motor = packet.motor_cmd()[index];
    motor.mode() = input.mode();
    motor.q() = input.q();
    motor.dq() = input.dq();
    motor.tau() = input.tau();
    motor.kp() = input.kp();
    motor.kd() = input.kd();
  }

  // Compute the SDK checksum from aligned words, excluding the CRC field.
  static_assert(sizeof(packet) % sizeof(std::uint32_t) == 0, "Expected word-aligned LowCmd");
  std::array<std::uint32_t, sizeof(packet) / sizeof(std::uint32_t) - 1> words{};
  std::memcpy(words.data(), &packet, sizeof(packet) - sizeof(packet.crc()));
  packet.crc() = ::crc32_core(words.data(), static_cast<std::uint32_t>(words.size()));

  // Check recent feedback immediately before writing the command.
  {
    std::lock_guard<std::mutex> lock(receive_mutex_);
    if (latest_lowstate_.mode_machine() != kModeMachine ||
        std::chrono::steady_clock::now() - latest_lowstate_received_ >= kMaxCommandStateAge) {
      return false;
    }
  }
  return lowcmd_publisher_.Write(packet);
}
```

### `g1_control/src/logger.cpp` 1–228행 전체 교체

로거는 기본 생성 옵션으로 `Io`를 만들고 CSV만 작성합니다. 골반과 몸통 IMU의 열 순서를 같은 함수로 작성합니다. 100 ms 주기는 한 곳에서 정의하고, `Ctrl+C`에 운영체제의 기본 종료 동작을 사용합니다.

```cpp
#include "io.hpp"

#include <chrono>
#include <cstdio>
#include <exception>
#include <iomanip>
#include <iterator>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

constexpr std::chrono::milliseconds kLogPeriod(100);
constexpr const char* kImuColumns[] = {
    "quaternion_w", "quaternion_x", "quaternion_y", "quaternion_z",
    "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s",
    "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2",
    "roll_rad", "pitch_rad", "yaw_rad", "temperature_raw",
};
constexpr const char* kMotorColumns[] = {
    "mode", "q_rad", "dq_rad_s", "ddq_rad_s2", "tau_est_nm",
    "temperature_casing_deg_c", "temperature_winding_deg_c", "voltage_v",
    "sensor_0", "sensor_1", "motorstate", "reserve_0", "reserve_1", "reserve_2", "reserve_3",
};
constexpr const char* kButtonColumns[g1::kGamepadButtons] = {
    "r1", "l1", "start", "select", "r2", "l2", "f1", "f2",
    "a", "b", "x", "y", "up", "right", "down", "left",
};

// Write and flush one complete CSV line from the application buffer.
void WriteLine(std::FILE* file, std::ostringstream& line) {
  line << '\n';
  if (!line) {
    throw std::runtime_error("could not format CSV line");
  }
  const std::string text = line.str();
  if (std::fwrite(text.data(), 1, text.size(), file) != text.size() || std::fflush(file) != 0) {
    throw std::runtime_error("could not write CSV line");
  }
}

// Write the named columns for one IMU.
void WriteImuHeader(std::ostream& row, const char* prefix) {
  for (const char* field : kImuColumns) {
    row << ',' << prefix << '_' << field;
  }
}

// Write the values of one IMU in column order.
void WriteImuValues(std::ostream& row, const unitree_hg::msg::dds_::IMUState_& imu) {
  for (float value : imu.quaternion()) {
    row << ',' << value;
  }
  for (float value : imu.gyroscope()) {
    row << ',' << value;
  }
  for (float value : imu.accelerometer()) {
    row << ',' << value;
  }
  for (float value : imu.rpy()) {
    row << ',' << value;
  }
  row << ',' << imu.temperature();
}

// Write the column names in the same order as the data row.
void WriteHeader(std::FILE* file) {
  const unitree_hg::msg::dds_::LowState_ state;
  std::ostringstream header;

  // Name the sample time, LowState metadata and pelvis IMU columns.
  header << "host_sample_monotonic_ns,version_0,version_1,mode_pr,mode_machine,tick";
  WriteImuHeader(header, "pelvis_imu");

  // Name all SDK motor slots, then the remaining raw LowState fields.
  for (std::size_t index = 0; index < g1::kMotorSlots; ++index) {
    for (const char* field : kMotorColumns) {
      header << ",motor_" << index << '_' << field;
    }
  }
  for (std::size_t index = 0; index < state.wireless_remote().size(); ++index) {
    header << ",wireless_remote_" << index;
  }
  for (std::size_t index = 0; index < state.reserve().size(); ++index) {
    header << ",reserve_" << index;
  }
  header << ",crc";

  // Name the decoded gamepad buttons and axes.
  for (const char* button : kButtonColumns) {
    header << ",gamepad_" << button;
  }
  header << ",gamepad_lx,gamepad_rx,gamepad_ry,gamepad_l2_axis,gamepad_ly";

  // Name the separate torso IMU receive time and data.
  header << ",torso_imu_received_monotonic_ns";
  WriteImuHeader(header, "torso_imu");
  WriteLine(file, header);
}

// Write one row from the latest I/O snapshots.
void WriteRow(std::FILE* file, const g1::Io& io,
              std::chrono::steady_clock::time_point sample_time) {
  const unitree_hg::msg::dds_::LowState_& state = io.GetLowState();
  const g1::MotorData& motors = io.GetMotors();
  const g1::GamepadData& gamepad = io.GetGamepad();
  const std::array<float, g1::kMotorSlots>& q = io.GetQ();
  const std::array<float, g1::kMotorSlots>& dq = io.GetDq();
  const std::array<float, g1::kMotorSlots>& ddq = io.GetDdq();
  const std::array<float, g1::kMotorSlots>& tau_est = io.GetTauEst();
  std::ostringstream row;
  row.imbue(std::locale::classic());
  row << std::setprecision(std::numeric_limits<float>::max_digits10);

  // Record sample time and the pelvis IMU from the same LowState packet.
  row << std::chrono::duration_cast<std::chrono::nanoseconds>(
             sample_time.time_since_epoch()).count()
      << ',' << state.version()[0] << ',' << state.version()[1]
      << ',' << static_cast<unsigned int>(state.mode_pr())
      << ',' << static_cast<unsigned int>(state.mode_machine())
      << ',' << state.tick();
  WriteImuValues(row, state.imu_state());

  // Write motor data in SDK slot order.
  for (std::size_t index = 0; index < g1::kMotorSlots; ++index) {
    row << ',' << static_cast<unsigned int>(motors.mode[index])
        << ',' << q[index] << ',' << dq[index] << ',' << ddq[index] << ',' << tau_est[index]
        << ',' << motors.temperature[index][0] << ',' << motors.temperature[index][1]
        << ',' << motors.voltage[index] << ',' << motors.sensor[index][0]
        << ',' << motors.sensor[index][1] << ',' << motors.state[index];
    for (std::uint32_t value : motors.reserve[index]) {
      row << ',' << value;
    }
  }

  // Preserve the raw remote bytes and record the decoded gamepad values.
  for (std::uint8_t value : state.wireless_remote()) {
    row << ',' << static_cast<unsigned int>(value);
  }
  for (std::uint32_t value : state.reserve()) {
    row << ',' << value;
  }
  row << ',' << state.crc();
  for (bool pressed : gamepad.buttons) {
    row << ',' << pressed;
  }
  row << ',' << gamepad.lx << ',' << gamepad.rx << ',' << gamepad.ry
      << ',' << gamepad.l2 << ',' << gamepad.ly;

  // Write the latest torso IMU, or blank fields before its first sample.
  const g1::TorsoImuData* torso_imu = io.GetTorsoImu();
  if (torso_imu != nullptr) {
    row << ',' << std::chrono::duration_cast<std::chrono::nanoseconds>(
               torso_imu->received.time_since_epoch()).count();
    WriteImuValues(row, torso_imu->imu);
  } else {
    row << std::string(1 + std::size(kImuColumns), ',');
  }
  WriteLine(file, row);
}

}  // namespace

// Open a CSV file and sample new robot data at 10 Hz.
int main(int argc, char** argv) {
  if (argc != 3) {
    std::fprintf(stderr, "Usage: %s <network-interface> <new-csv-file>\n", argv[0]);
    return 2;
  }

  // Create the CSV without overwriting an existing recording.
  std::FILE* file = std::fopen(argv[2], "wx");
  if (file == nullptr) {
    std::perror(argv[2]);
    return 1;
  }

  try {
    // Use the default receive-only I/O configuration.
    g1::Io io(argv[1]);
    WriteHeader(file);

    // Keep a 100 ms schedule and skip missed cycles after a slow write.
    auto next_sample = std::chrono::steady_clock::now();
    while (true) {
      if (io.Update()) {
        WriteRow(file, io, std::chrono::steady_clock::now());
      }

      next_sample += kLogPeriod;
      const auto now = std::chrono::steady_clock::now();
      if (next_sample <= now) {
        next_sample = now + kLogPeriod;
      }
      std::this_thread::sleep_until(next_sample);
    }
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
  }

  std::fclose(file);
  return 1;
}
```

### `CMakeLists.txt` 13–19행 교체

현재 실행 파일 이름은 `g1_proprioception`입니다. 소스 경로와 프로젝트 내부 헤더 경로를 새 레이아웃에 맞춥니다. CMake 최소 버전 3.16, C++17, Linux의 기존 Cyclone DDS 링크 설정은 유지합니다.

```cmake
add_executable(g1_proprioception
    g1_control/src/logger.cpp
    g1_control/src/g1_23dof/io.cpp
)
target_include_directories(g1_proprioception PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/g1_control/lib/g1_23dof"
)
target_compile_features(g1_proprioception PRIVATE cxx_std_17)
set_target_properties(g1_proprioception PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(g1_proprioception PRIVATE unitree_sdk2)
```

### `README.md` 빌드 및 실행 안내

Jetson용 별도 빌드 디렉터리, SDK2 경로, 라이브러리 확인과 실행 명령을 [README의 Jetson 빌드 및 실행](README.md#jetson에서-빌드-및-실행)에 정리했습니다. `lo`(`127.0.0.1`)는 Jetson의 루프백에서 DDS 도메인 `0`으로 `rt/lowstate`를 제공하는 로컬 발행자가 있을 때 사용합니다.

## 적용 및 검증 결과

- Claude가 승인된 소스와 빌드 설정을 적용했습니다. Codex가 `io.hpp`, `io.cpp`, `logger.cpp`와 CMake 대상 블록이 승인 문서의 코드와 일치하는 것을 확인했습니다.
- x86_64에서 g++ 13.3.0, CMake 3.28.3, Unitree SDK2 `b7fec60`으로 `-std=c++17 -Wall -Wextra -Werror` 빌드를 통과했습니다. `ldd`에서 Cyclone DDS C/C++ 라이브러리가 같은 SDK2 체크아웃에서 로드됐습니다.
- 로컬 모의 DDS에서 보조 IMU가 있는 경우와 없는 경우를 각각 실행했습니다. 두 파일 모두 헤더 626개에 맞춰 데이터 행 22개를 평균 10.00 Hz로 기록했습니다. 원시 모터 슬롯 35개, 23개 관절값, 두 IMU와 게임패드 버튼·축, 보조 IMU 미수신 시 빈 칸, 수신 중단 시 행 생략, `Ctrl+C` 종료와 파일 덮어쓰기 방지를 확인했습니다.
- 모의 `rt/lowcmd` 구독자로 기본 수신 설정에서는 명령이 발행되지 않고, 발행을 켠 상태에서는 SDK CRC가 맞는 명령이 한 프레임 전달됨을 확인했습니다. 잘못된 모드, 미사용 슬롯 활성화, 비유한 입력과 오래된 수신 상태의 거부도 확인했습니다.

## 검수에서 확인한 동작

- 송신 `LowCmd_`에는 CRC를 계산합니다. 수신 `LowState_`의 CRC는 원시 열에 기록하며, 현재 수신 경로에서 별도로 검증하지 않습니다.
- 명령 발행 시 100 ms 기준은 마지막 DDS 수신 시각에 적용됩니다. 제어 호출부가 명령 계산에 사용한 스냅샷의 시각은 호출부에서 관리합니다.
- CSV의 호스트 샘플 시각과 몸통 IMU 수신 시각은 서로 다른 이벤트의 시각입니다. 몸통 값이 반복된 행은 수신 시각으로 확인할 수 있습니다.

Jetson Orin NX의 g++ 9.4.0·CMake 3.16.3 환경에서 빌드하거나 G1 실기에서 수신·구동하는 검증은 남아 있습니다.
