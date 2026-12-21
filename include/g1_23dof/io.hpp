// The robot interface: DDS network, LowState in, LowCmd out.
//
// Receiving side: DDS network and LowState (StateReader). Sending side: motor commands as LowCmd on rt/lowcmd
// (CommandPublisher); it also listens to that topic to notice another program that commands the motors.
//
// io.cpp (StateReader and the whole sending side) is compiled once, into g1_control. The read-only g1_diagnostics links
// g1_base only: it uses the inline receiving functions below with its own subscriber, never io.cpp. The declarations
// of the sending side emit no code where they are not used; tests/test_no_sending_code.sh checks g1_base and
// g1_diagnostics for sending code.
//
// The PD controller runs inside the motors (motor-side PD):
//   tau_motor = kp * (q - q_measured) + kd * (dq - dq_measured) + tau
// We send q, dq, kp, kd and tau; the torque is computed by the robot, never here. The motor evaluates this law in its
// own loop with its own measurements, also between two of our commands. That is why the gains are part of every
// command, and why Passive is a command too and not the absence of one. What the motors do when commands stop is not
// confirmed.
#ifndef G1_IO_HPP
#define G1_IO_HPP

#include <unitree/dds_wrapper/common/crc.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <mutex>
#include <string>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "g1_23dof/gamepad.hpp"
#include "g1_23dof/types.hpp"

namespace g1 {

// ------------------------------------------------------------------------------------------------- receiving side

using LowStateMsg = unitree_hg::msg::dds_::LowState_;

inline constexpr const char* kLowStateTopic = "rt/lowstate";
inline constexpr std::uint8_t kModePr = 0;  // ankles in pitch / roll coordinates; mode_machine is sent back as received

// DDS networks. Simulation is always domain 1 on the loopback interface; nothing can change that.
inline void open_simulation_network() {
  unsetenv("CYCLONEDDS_URI");  // CycloneDDS would otherwise read extra settings from this variable
  unitree::robot::ChannelFactory::Instance()->Init(1, "lo");
}
inline constexpr int kHardwareDomain = 0;  // the robot
inline void open_hardware_network(const std::string& interface) {
  unsetenv("CYCLONEDDS_URI");
  unitree::robot::ChannelFactory::Instance()->Init(kHardwareDomain, interface);
}

// No valid LowState for longer than this is a fault. Reviewed safety value, like those in fsm.hpp.
inline constexpr std::int64_t kStateTimeoutNs = 20'000'000;

// Ends the process without running destructors. The SDK has no way to wait for a running callback, so subscribers and
// everything their callbacks use must live until the process is gone.
[[noreturn]] inline void finish_process(int exit_code) {
  std::fflush(nullptr);
  std::_Exit(exit_code);
}

// Helpers of message_crc() and decode().
namespace detail {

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
inline void copy(Destination& destination, const Source& source) {
  static_assert(sizeof(Destination) == sizeof(Source));
  std::memcpy(&destination, source.data(), sizeof destination);
}

inline bool finite(std::initializer_list<float> values) {
  return std::all_of(values.begin(), values.end(), [](float value) { return std::isfinite(value); });
}

}  // namespace detail

// CRC of the SDK over the message without its last word. The C++ message object contains padding bytes of undefined
// value; they count as zero, as on the robot.
inline std::uint32_t message_crc(const LowStateMsg& message) {
  detail::WireLowState wire;
  std::memset(&wire, 0, sizeof wire);
  detail::copy(wire.version, message.version());
  wire.mode_pr = message.mode_pr();
  wire.mode_machine = message.mode_machine();
  wire.tick = message.tick();
  const auto& imu = message.imu_state();
  detail::copy(wire.imu.quaternion, imu.quaternion());
  detail::copy(wire.imu.gyro, imu.gyroscope());
  detail::copy(wire.imu.acc, imu.accelerometer());
  detail::copy(wire.imu.rpy, imu.rpy());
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
    detail::copy(to.temperature, from.temperature());
    detail::copy(to.sensor, from.sensor());
    detail::copy(to.reserve, from.reserve());
  }
  detail::copy(wire.remote, message.wireless_remote());
  detail::copy(wire.reserve, message.reserve());

  std::array<std::uint32_t, sizeof(detail::WireLowState) / 4> words;
  std::memcpy(words.data(), &wire, sizeof wire);
  return crc32_core(words.data(), static_cast<std::uint32_t>(words.size() - 1));
}

enum class Reject { None, Crc, NotFinite };
inline const char* to_string(Reject reason) {
  switch (reason) {
    case Reject::None: return "valid";
    case Reject::Crc: return "crc";
    case Reject::NotFinite: return "value not finite";
  }
  return "?";
}

// Checks a message completely and converts it. `state` is written only if the result is Reject::None.
// Order: CRC, every float of all 35 slots finite.
// CRC first: the other checks mean nothing for a damaged message. mode_machine and mode_pr are not checked: this
// controller is for the G1 23-DoF (it reports mode_machine 4) with mode_pr 0 only, and g1_diagnostics shows both before
// a run.
inline Reject decode(const LowStateMsg& message, RobotState& state) {
  if (message.crc() != message_crc(message)) return Reject::Crc;
  for (const auto& motor : message.motor_state()) {
    if (!detail::finite({motor.q(), motor.dq(), motor.ddq(), motor.tau_est(), motor.vol()})) return Reject::NotFinite;
  }
  const auto& imu = message.imu_state();
  for (std::size_t i = 0; i < 3; ++i) {
    if (!detail::finite({imu.gyroscope()[i], imu.accelerometer()[i], imu.rpy()[i]})) return Reject::NotFinite;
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

// What the control loop gets from one read.
struct StateSnapshot {
  RobotState state;              // newest valid LowState
  Gamepad gamepad;               // of the same message
  std::uint8_t mode_machine = 0;  // of the same message; every LowCmd carries it back unchanged, as the Unitree SDK does
  std::int64_t received_ns = 0;  // when it arrived; 0 = none yet
  // Events since the previous read. They are remembered here because a 100 Hz loop would otherwise miss those that
  // are over before it looks. A rejected message changes nothing here: it only makes the gap longer.
  std::int64_t longest_gap_ns = 0;  // longest time between two valid messages
  bool exit_pressed = false;        // Select was or is pressed on the gamepad
};

namespace detail {

// A valid LowState arrived at `now`: newest sample, and the events since the last read. StateReader::receive and the
// subscriber of g1_diagnostics both use it, under their own lock.
inline void add_valid(StateSnapshot& snapshot, const LowStateMsg& message, const RobotState& state, std::int64_t now) {
  if (snapshot.received_ns != 0) {
    snapshot.longest_gap_ns = std::max(snapshot.longest_gap_ns, now - snapshot.received_ns);
  }
  snapshot.state = state;
  snapshot.received_ns = now;
  snapshot.gamepad = decode_gamepad(message.wireless_remote());
  snapshot.mode_machine = message.mode_machine();
  snapshot.exit_pressed |= exit_pressed(snapshot.gamepad);
}

}  // namespace detail

// Receives LowState and keeps the newest valid sample. The robot sends more often than the control loop reads: the
// callback, in a thread of the SDK, checks and converts every message; read() hands out one consistent copy.
class StateReader {
 public:
  void start();  // subscribes; the network must be open. The reader must never be destroyed afterwards

  // The newest sample with the events since the previous read. Clears the events.
  StateSnapshot read();
  // For the second look in a cycle: what has happened since the last read(). The events stay for the next one.
  StateSnapshot peek();

  void receive(const LowStateMsg& message);  // the LowState callback; tests call it directly

 private:
  std::mutex mutex_;  // protects everything below except the subscriber
  StateSnapshot latest_;

  unitree::robot::ChannelSubscriber<LowStateMsg> subscriber_{kLowStateTopic};
};

// --------------------------------------------------------------------------------------------------- sending side

using LowCmdMsg = unitree_hg::msg::dds_::LowCmd_;
inline constexpr const char* kLowCmdTopic = "rt/lowcmd";

std::uint32_t message_crc(const LowCmdMsg& message);  // same rule as for LowState

// Both command functions build a complete LowCmd: motor mode 1 (enabled) for the 23 joints, dq = 0 and tau = 0;
// every other slot stays mode 0 with all values zero. `mode_machine` is the one the robot reports in LowState, sent back
// unchanged as in the Unitree SDK (the G1 23-DoF reports 4); mode_pr is kModePr. CRC included. Sending is
// CommandPublisher::publish.

inline constexpr float kPassiveKd = 3;  // [N m s/rad], every joint. Reviewed safety value

// Damping only (kp = 0, so q has no effect): tau = -kd * dq_measured. It takes energy out of every motion, whatever the
// pose is. It does not hold the robot up.
LowCmdMsg passive_command(std::uint8_t mode_machine);

// Position PD towards `q_target` [rad] with stiffness `kp` [N m/rad] and damping `kd` [N m s/rad]. FixStand and RL both
// use it with the training gains; the FSM gives the FixStand target, the policy the RL target. The target is not
// clamped, as in the training: the policy makes torque through the distance between target and measured position.
LowCmdMsg position_command(std::uint8_t mode_machine, const JointArray& q_target, const JointArray& kp,
                           const JointArray& kd);

class CommandPublisher {
 public:
  void start();  // opens the topic; the network must be open. Must never be destroyed afterwards

  bool publish(const LowCmdMsg& message);  // false = the SDK reports a failure

  // Time of the last LowCmd on the topic that did not come from us; 0 = never. A program that has opened the topic
  // but sends nothing cannot be noticed, and one single message can get lost in the SDK.
  std::int64_t last_foreign_ns() const;

  void receive(const LowCmdMsg& message);  // the LowCmd callback; tests call it directly

 private:
  // Our own messages come back through the subscription. They are recognised by the CRC of their content. 13 messages
  // are the last 0.13 s of sending.
  static constexpr std::size_t kRemembered = 13;
  mutable std::mutex mutex_;
  std::array<std::uint32_t, kRemembered> sent_{};  // ring, `sent_count_ % kRemembered` is the oldest
  std::size_t sent_count_ = 0;
  std::int64_t last_foreign_ns_ = 0;

  unitree::robot::ChannelPublisher<LowCmdMsg> publisher_{kLowCmdTopic};
  unitree::robot::ChannelSubscriber<LowCmdMsg> subscriber_{kLowCmdTopic};
};

}  // namespace g1

#endif  // G1_IO_HPP
