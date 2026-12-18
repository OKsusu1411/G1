#include "command_publisher.hpp"

#include <unitree/dds_wrapper/common/crc.h>

#include <algorithm>
#include <array>
#include <cstring>

#include "io.hpp"

namespace g1 {
namespace {

constexpr float kPassiveKd = 3;  // [N m s/rad], every joint. Reviewed safety value

// Memory layout of the LowCmd class, see WireLowState in io.cpp.
struct WireMotorCmd {
  std::uint8_t mode;
  float q, dq, tau, kp, kd;
  std::uint32_t reserve;
};
struct WireLowCmd {
  std::uint8_t mode_pr, mode_machine;
  WireMotorCmd motor[kMotorSlots];
  std::uint32_t reserve[4];
  std::uint32_t crc;
};
static_assert(sizeof(WireMotorCmd) == sizeof(unitree_hg::msg::dds_::MotorCmd_));
static_assert(sizeof(WireLowCmd) == sizeof(LowCmdMsg));
static_assert(offsetof(WireLowCmd, crc) == sizeof(WireLowCmd) - 4);

}  // namespace

std::uint32_t message_crc(const LowCmdMsg& message) {
  WireLowCmd wire;
  std::memset(&wire, 0, sizeof wire);
  wire.mode_pr = message.mode_pr();
  wire.mode_machine = message.mode_machine();
  for (std::size_t slot = 0; slot < kMotorSlots; ++slot) {
    const auto& from = message.motor_cmd()[slot];
    auto& to = wire.motor[slot];
    to.mode = from.mode();
    to.q = from.q();
    to.dq = from.dq();
    to.tau = from.tau();
    to.kp = from.kp();
    to.kd = from.kd();
    to.reserve = from.reserve();
  }
  static_assert(sizeof wire.reserve == sizeof message.reserve());
  std::memcpy(wire.reserve, message.reserve().data(), sizeof wire.reserve);

  std::array<std::uint32_t, sizeof(WireLowCmd) / 4> words;
  std::memcpy(words.data(), &wire, sizeof wire);
  return crc32_core(words.data(), static_cast<std::uint32_t>(words.size() - 1));
}

// Joint order -> motor slots. The slots without a motor stay zero with mode 0 (disabled), so nothing is ever commanded
// there. mode_machine and mode_pr say how the slots and the ankle angles are meant; the CRC covers all of it.
LowCmdMsg position_command(std::uint8_t mode_machine, const JointArray& q_target, const JointArray& kp,
                           const JointArray& kd) {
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
