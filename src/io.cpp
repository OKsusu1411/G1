#include "io.hpp"

#include <unitree/dds_wrapper/common/crc.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <unitree/robot/channel/channel_factory.hpp>

#include "gamepad.hpp"

namespace g1 {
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
static_assert(sizeof(WireImu) == sizeof(ImuMsg));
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

void open_hardware_network(int domain, const std::string& interface) {
  unsetenv("CYCLONEDDS_URI");
  unitree::robot::ChannelFactory::Instance()->Init(domain, interface);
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
    case Reject::Quaternion: return "quaternion norm";
    case Reject::ModeMachine: return "mode_machine is not 10";
    case Reject::ModePr: return "mode_pr is not 0";
    case Reject::Count: break;
  }
  return "?";
}

Reject decode(const LowStateMsg& message, RobotState& state) {
  if (message.crc() != message_crc(message)) return Reject::Crc;
  if (message.mode_machine() != kModeMachine) return Reject::ModeMachine;
  if (message.mode_pr() != kModePr) return Reject::ModePr;
  for (const auto& motor : message.motor_state()) {
    if (!finite({motor.q(), motor.dq(), motor.ddq(), motor.tau_est(), motor.vol()})) return Reject::NotFinite;
  }
  const auto& imu = message.imu_state();
  for (std::size_t i = 0; i < 3; ++i) {
    if (!finite({imu.gyroscope()[i], imu.accelerometer()[i], imu.rpy()[i]})) return Reject::NotFinite;
  }
  double norm_squared = 0;
  for (float value : imu.quaternion()) {
    if (!std::isfinite(value)) return Reject::NotFinite;
    norm_squared += static_cast<double>(value) * value;
  }
  const double norm = std::sqrt(norm_squared);
  if (!(norm >= 0.9 && norm <= 1.1)) return Reject::Quaternion;

  state.tick = message.tick();
  for (int i = 0; i < kJoints; ++i) {
    const auto& motor = message.motor_state()[static_cast<std::size_t>(kJointSlots[i])];
    state.q[i] = motor.q();
    state.dq[i] = motor.dq();
    state.tau_est[i] = motor.tau_est();
    state.motor_error[i] = motor.motorstate();
    state.winding_temp[i] = motor.temperature()[1];
  }
  state.quaternion = imu.quaternion();
  state.gyro = imu.gyroscope();
  state.acc = imu.accelerometer();
  state.remote = message.wireless_remote();
  return Reject::None;
}

void StateReader::start() {
  state_subscriber_.InitChannel([this](const void* message) { receive(*static_cast<const LowStateMsg*>(message)); });
  torso_subscriber_.InitChannel([this](const void* message) {
    const auto& imu = *static_cast<const ImuMsg*>(message);
    const std::lock_guard<std::mutex> lock(mutex_);
    latest_.torso = {now_ns(), imu.quaternion(), imu.gyroscope(), imu.accelerometer()};
  });
}

void StateReader::receive(const LowStateMsg& message) {
  RobotState state;
  const Reject result = decode(message, state);  // outside the lock
  const bool stop_chord = result == Reject::None && is_stop_chord(decode_gamepad(state.remote));

  const std::lock_guard<std::mutex> lock(mutex_);
  if (result != Reject::None) {
    ++counters_.rejected[static_cast<std::size_t>(result)];
    latest_.last_reject = result;
    latest_.reject_streak = std::max(latest_.reject_streak, ++current_streak_);
    latest_.wrong_mode |= result == Reject::ModeMachine || result == Reject::ModePr;
    return;
  }
  ++counters_.accepted;
  current_streak_ = 0;
  const std::int64_t now = now_ns();
  if (latest_.received_ns != 0) {
    latest_.longest_gap_ns = std::max(latest_.longest_gap_ns, now - latest_.received_ns);
  }
  latest_.state = state;
  latest_.received_ns = now;
  latest_.stop_chord |= stop_chord;
}

StateSnapshot StateReader::read() {
  const std::lock_guard<std::mutex> lock(mutex_);
  const StateSnapshot result = latest_;
  latest_.reject_streak = current_streak_;  // a streak that is still running goes on
  latest_.longest_gap_ns = 0;
  latest_.wrong_mode = false;
  latest_.stop_chord = is_stop_chord(decode_gamepad(latest_.state.remote));  // still held
  return result;
}

std::uint32_t StateReader::Counters::rejected_total() const {
  std::uint32_t sum = 0;
  for (std::uint32_t count : rejected) sum += count;
  return sum;
}

StateReader::Counters StateReader::counters() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return counters_;
}

}  // namespace g1
