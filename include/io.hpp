// Receiving side of the robot interface: DDS network and LowState. This file cannot send anything to a motor;
// the read-only g1_diagnostics uses it without command_publisher.hpp.
#ifndef G1_IO_HPP
#define G1_IO_HPP

#include <cstdint>
#include <mutex>
#include <string>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "gamepad.hpp"
#include "types.hpp"

namespace g1 {

using LowStateMsg = unitree_hg::msg::dds_::LowState_;

inline constexpr const char* kLowStateTopic = "rt/lowstate";
inline constexpr std::uint8_t kModePr = 0;  // ankles in pitch / roll coordinates; mode_machine is sent back as received

// DDS networks. Simulation is always domain 1 on the loopback interface; nothing can change that.
void open_simulation_network();
inline constexpr int kHardwareDomain = 0;  // the robot
void open_hardware_network(const std::string& interface);

// No valid LowState for longer than this is a fault. Reviewed safety value, like those in fsm.cpp.
inline constexpr std::int64_t kStateTimeoutNs = 20'000'000;

// Ends the process without running destructors. The SDK has no way to wait for a running callback, so subscribers and
// everything their callbacks use must live until the process is gone.
[[noreturn]] void finish_process(int exit_code);

// CRC of the SDK over the message without its last word. The C++ message object contains padding bytes of undefined
// value; they count as zero, as on the robot.
std::uint32_t message_crc(const LowStateMsg& message);

enum class Reject { None, Crc, NotFinite, Quaternion };
const char* to_string(Reject reason);

// Checks a message completely and converts it. `state` is written only if the result is Reject::None.
// Order: CRC, every float of all 35 slots finite, quaternion norm 0.9 .. 1.1. mode_machine and mode_pr are not checked.
Reject decode(const LowStateMsg& message, RobotState& state);

// What the control loop gets from one read.
struct StateSnapshot {
  RobotState state;              // newest valid LowState
  Gamepad gamepad;               // of the same message
  std::uint8_t mode_machine = 0;  // of the same message; every LowCmd carries it back unchanged, as the Unitree SDK does
  std::int64_t received_ns = 0;  // when it arrived; 0 = none yet
  // Events since the previous read. They are remembered here because a 100 Hz loop would otherwise miss those that
  // are over before it looks. A rejected message changes nothing here: it only makes the gap longer.
  std::int64_t longest_gap_ns = 0;  // longest time between two valid messages
  bool stop_pressed = false;        // the emergency stop button was or is pressed on the gamepad
  bool exit_pressed = false;        // the same for Select
};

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

}  // namespace g1

#endif  // G1_IO_HPP
