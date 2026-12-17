// Sending side of the robot interface: JointCommand -> LowCmd on rt/lowcmd. It also listens to that topic to notice
// another program that commands the motors.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <mutex>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "joint_command.hpp"

namespace g1 {

using LowCmdMsg = unitree_hg::msg::dds_::LowCmd_;
inline constexpr const char* kLowCmdTopic = "rt/lowcmd";

std::uint32_t message_crc(const LowCmdMsg& message);  // same rule as for LowState, see io.hpp

// Motor mode 1 (enabled) for the 23 joints; every other slot stays mode 0 with all values zero. CRC included.
LowCmdMsg encode(const JointCommand& command);

enum class SendResult { Sent, Failed, NotValid, ForeignCommand };

class CommandPublisher {
 public:
  void start();  // opens the topic; the network must be open. Must never be destroyed afterwards

  // Sends the command, unless directly before the write
  // - another program has sent one since the caller looked (`foreign_seen_ns` = last_foreign_ns() at that time), or
  // - `still_valid` returns false: the reasons for the command no longer hold.
  SendResult publish(const JointCommand& command, std::int64_t foreign_seen_ns, const std::function<bool()>& still_valid);

  // Time directly before the last write; 0 = none yet. For the control loop only, like publish().
  std::int64_t last_write_ns() const { return last_write_ns_; }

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

  std::int64_t last_write_ns_ = 0;  // used by the control loop only

  unitree::robot::ChannelPublisher<LowCmdMsg> publisher_{kLowCmdTopic};
  unitree::robot::ChannelSubscriber<LowCmdMsg> subscriber_{kLowCmdTopic};
};

}  // namespace g1
