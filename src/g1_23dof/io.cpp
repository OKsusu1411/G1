// The controller's robot interface: StateReader and the whole sending side. Compiled once, into g1_control only; the
// read-only g1_diagnostics never links it (CMakeLists.txt). The inline receiving functions are in io.hpp.
#include "g1_23dof/io.hpp"

#include <unitree/dds_wrapper/common/crc.h>

#include <algorithm>
#include <array>
#include <cstring>

namespace g1 {

// ------------------------------------------------------------------------------------------------- receiving side

void StateReader::start() {
  subscriber_.InitChannel([this](const void* message) { receive(*static_cast<const LowStateMsg*>(message)); });
}

void StateReader::receive(const LowStateMsg& message) {
  RobotState state;
  // Outside the lock: the control loop must not wait for it. A rejected message is dropped; if no valid one follows,
  // the control loop finds the gap (kStateTimeoutNs).
  if (decode(message, state) != Reject::None) return;

  const std::lock_guard<std::mutex> lock(mutex_);
  detail::add_valid(latest_, message, state, now_ns());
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

// --------------------------------------------------------------------------------------------------- sending side
namespace {

// Memory layout of the LowCmd class, see detail::WireLowState in io.hpp.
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

}  // namespace g1
