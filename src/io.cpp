// One source, two objects (CMakeLists.txt). Without G1_IO_TRANSMIT only the receiving side is compiled: that object is
// part of g1_base, which the read-only g1_diagnostics links. With G1_IO_TRANSMIT (target g1_io_transmit, part of
// g1_control only) only the sending side is compiled. The two sides never share an object file.
#include "io.hpp"

#include <unitree/dds_wrapper/common/crc.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <unitree/robot/channel/channel_factory.hpp>

namespace g1 {

#ifndef G1_IO_TRANSMIT
// ------------------------------------------------------------------------------------------------- receiving side
namespace {

// Plain copy of the memory layout of the LowState class. Filling a zeroed struct defines the padding bytes that enter
// the CRC.
struct WireImu {
  float quaternion[4], gyro[3], acc[3], rpy[3];
  std::int16_t temperature;
};
struct WireMotorState {
  std::uint8_t mode;
  float q, dq, ddq, tau_est;
  std::int16_t temperature[2];
  float voltage;
  std::uint32_t sensor[2], motorstate, reserve[4];
};
struct WireLowState {
  std::uint32_t version[2];
  std::uint8_t mode_pr, mode_machine;
  std::uint32_t tick;
  WireImu imu;
  WireMotorState motor[kMotorSlots];
  std::uint8_t remote[40];
  std::uint32_t reserve[4];
  std::uint32_t crc;
};
static_assert(sizeof(WireImu) == sizeof(unitree_hg::msg::dds_::IMUState_));
static_assert(sizeof(WireMotorState) == sizeof(unitree_hg::msg::dds_::MotorState_));
static_assert(sizeof(WireLowState) == sizeof(LowStateMsg));
static_assert(offsetof(WireLowState, crc) == sizeof(WireLowState) - 4);

template <class Destination, class Source>
void copy(Destination& destination, const Source& source) {
  static_assert(sizeof(Destination) == sizeof(Source));
  std::memcpy(&destination, source.data(), sizeof destination);
}

bool finite(std::initializer_list<float> values) {
  return std::all_of(values.begin(), values.end(), [](float value) { return std::isfinite(value); });
}

}  // namespace

void open_simulation_network() {
  unsetenv("CYCLONEDDS_URI");  // CycloneDDS would otherwise read extra settings from this variable
  unitree::robot::ChannelFactory::Instance()->Init(1, "lo");
}

void open_hardware_network(const std::string& interface) {
  unsetenv("CYCLONEDDS_URI");
  unitree::robot::ChannelFactory::Instance()->Init(kHardwareDomain, interface);
}

void finish_process(int exit_code) {
  std::fflush(nullptr);
  std::_Exit(exit_code);
}

std::uint32_t message_crc(const LowStateMsg& message) {
  WireLowState wire;
  std::memset(&wire, 0, sizeof wire);
  copy(wire.version, message.version());
  wire.mode_pr = message.mode_pr();
  wire.mode_machine = message.mode_machine();
  wire.tick = message.tick();
  const auto& imu = message.imu_state();
  copy(wire.imu.quaternion, imu.quaternion());
  copy(wire.imu.gyro, imu.gyroscope());
  copy(wire.imu.acc, imu.accelerometer());
  copy(wire.imu.rpy, imu.rpy());
  wire.imu.temperature = imu.temperature();
  for (std::size_t slot = 0; slot < kMotorSlots; ++slot) {
    const auto& from = message.motor_state()[slot];
    auto& to = wire.motor[slot];
    to.mode = from.mode();
    to.q = from.q();
    to.dq = from.dq();
    to.ddq = from.ddq();
    to.tau_est = from.tau_est();
    to.voltage = from.vol();
    to.motorstate = from.motorstate();
    copy(to.temperature, from.temperature());
    copy(to.sensor, from.sensor());
    copy(to.reserve, from.reserve());
  }
  copy(wire.remote, message.wireless_remote());
  copy(wire.reserve, message.reserve());

  std::array<std::uint32_t, sizeof(WireLowState) / 4> words;
  std::memcpy(words.data(), &wire, sizeof wire);
  return crc32_core(words.data(), static_cast<std::uint32_t>(words.size() - 1));
}

const char* to_string(Reject reason) {
  switch (reason) {
    case Reject::None: return "valid";
    case Reject::Crc: return "crc";
    case Reject::NotFinite: return "value not finite";
  }
  return "?";
}

// CRC first: the other checks mean nothing for a damaged message. mode_machine and mode_pr are not checked: this
// controller is for the G1 23-DoF (it reports mode_machine 4) with mode_pr 0 only, and g1_diagnostics shows both before
// a run.
Reject decode(const LowStateMsg& message, RobotState& state) {
  if (message.crc() != message_crc(message)) return Reject::Crc;
  for (const auto& motor : message.motor_state()) {
    if (!finite({motor.q(), motor.dq(), motor.ddq(), motor.tau_est(), motor.vol()})) return Reject::NotFinite;
  }
  const auto& imu = message.imu_state();
  for (std::size_t i = 0; i < 3; ++i) {
    if (!finite({imu.gyroscope()[i], imu.accelerometer()[i], imu.rpy()[i]})) return Reject::NotFinite;
  }
  for (float value : imu.quaternion()) {
    if (!std::isfinite(value)) return Reject::NotFinite;
  }

  for (int i = 0; i < kJoints; ++i) {
    const auto& motor = message.motor_state()[static_cast<std::size_t>(kJointSlots[i])];
    state.q[i] = motor.q();
    state.dq[i] = motor.dq();
  }
  state.quaternion = imu.quaternion();
  state.gyro = imu.gyroscope();
  return Reject::None;
}

void StateReader::start() {
  subscriber_.InitChannel([this](const void* message) { receive(*static_cast<const LowStateMsg*>(message)); });
}

void StateReader::receive(const LowStateMsg& message) {
  RobotState state;
  // Outside the lock: the control loop must not wait for it. A rejected message is dropped; if no valid one follows,
  // the control loop finds the gap (kStateTimeoutNs).
  if (decode(message, state) != Reject::None) return;

  const std::lock_guard<std::mutex> lock(mutex_);
  const std::int64_t now = now_ns();
  if (latest_.received_ns != 0) latest_.longest_gap_ns = std::max(latest_.longest_gap_ns, now - latest_.received_ns);
  latest_.state = state;
  latest_.received_ns = now;
  latest_.gamepad = decode_gamepad(message.wireless_remote());
  latest_.mode_machine = message.mode_machine();
  latest_.exit_pressed |= exit_pressed(latest_.gamepad);
}

StateSnapshot StateReader::read() {
  const std::lock_guard<std::mutex> lock(mutex_);
  StateSnapshot result = latest_;
  result.exit_pressed |= exit_pressed(latest_.gamepad);  // pressed since the previous read, or still held
  latest_.longest_gap_ns = 0;
  latest_.exit_pressed = false;
  return result;
}

StateSnapshot StateReader::peek() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

#else  // G1_IO_TRANSMIT
// --------------------------------------------------------------------------------------------------- sending side
namespace {

constexpr float kPassiveKd = 3;  // [N m s/rad], every joint. Reviewed safety value

// Memory layout of the LowCmd class, see WireLowState of the receiving side.
struct MotorCmd {
  std::uint8_t mode;
  float q, dq, tau, kp, kd;
  std::uint32_t reserve;
};
struct LowCmd {
  std::uint8_t mode_pr, mode_machine;
  MotorCmd motor[kMotorSlots];
  std::uint32_t reserve[4];
  std::uint32_t crc;
};

}  // namespace

std::uint32_t message_crc(const LowCmdMsg& message) {
  LowCmd cmd;
  std::memset(&cmd, 0, sizeof cmd);
  cmd.mode_pr = message.mode_pr();
  cmd.mode_machine = message.mode_machine();
  for (std::size_t slot = 0; slot < kMotorSlots; ++slot) {
    const auto& from = message.motor_cmd()[slot];
    auto& to = cmd.motor[slot];
    to.mode = from.mode();
    to.q = from.q();
    to.dq = from.dq();
    to.tau = from.tau();
    to.kp = from.kp();
    to.kd = from.kd();
    to.reserve = from.reserve();
  }
  static_assert(sizeof cmd.reserve == sizeof message.reserve());
  std::memcpy(cmd.reserve, message.reserve().data(), sizeof cmd.reserve);

  std::array<std::uint32_t, sizeof(LowCmd) / 4> words;
  std::memcpy(words.data(), &cmd, sizeof cmd);
  return crc32_core(words.data(), static_cast<std::uint32_t>(words.size() - 1));
}

// Joint order -> motor slots. The slots without a motor stay zero with mode 0 (disabled), so nothing is ever commanded
// there. mode_machine and mode_pr say how the slots and the ankle angles are meant; the CRC covers all of it.
LowCmdMsg position_command(std::uint8_t mode_machine, const JointArray& q_target, const JointArray& kp, const JointArray& kd) {
  LowCmdMsg message;  // all zero
  message.mode_pr(kModePr);
  message.mode_machine(mode_machine);
  for (int i = 0; i < kJoints; ++i) {
    auto& motor = message.motor_cmd()[static_cast<std::size_t>(kJointSlots[i])];
    motor.mode(1);
    motor.q(q_target[i]);
    motor.kp(kp[i]);
    motor.kd(kd[i]);
  }
  message.crc(message_crc(message));
  return message;
}

// The same motor law with kp = 0 and q = 0.
LowCmdMsg passive_command(std::uint8_t mode_machine) {
  JointArray kd;
  kd.fill(kPassiveKd);
  return position_command(mode_machine, {}, {}, kd);
}

void CommandPublisher::start() {
  subscriber_.InitChannel([this](const void* message) { receive(*static_cast<const LowCmdMsg*>(message)); });
  publisher_.InitChannel();
}

bool CommandPublisher::publish(const LowCmdMsg& message) {
  {
    // Before the write, because the message can come back before Write returns. It stays also if Write reports a
    // failure: nobody knows whether the message has left.
    const std::lock_guard<std::mutex> lock(mutex_);
    sent_[sent_count_++ % kRemembered] = message.crc();
  }
  return publisher_.Write(message);
}

void CommandPublisher::receive(const LowCmdMsg& message) {
  const std::uint32_t crc = message_crc(message);
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto end = sent_.begin() + static_cast<std::ptrdiff_t>(std::min(sent_count_, kRemembered));
  const bool ours = crc == message.crc() && std::find(sent_.begin(), end, crc) != end;
  if (!ours) last_foreign_ns_ = now_ns();
}

std::int64_t CommandPublisher::last_foreign_ns() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return last_foreign_ns_;
}

#endif  // G1_IO_TRANSMIT

}  // namespace g1
