// Receiving side of the robot interface: DDS network, LowState, torso IMU. This file cannot send anything to a motor;
// the read-only g1_diagnostics uses it without command_publisher.hpp.
#ifndef G1_IO_HPP
#define G1_IO_HPP

#include <array>
#include <cstdint>
#include <mutex>
#include <string>
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "types.hpp"

namespace g1 {

using LowStateMsg = unitree_hg::msg::dds_::LowState_;
using ImuMsg = unitree_hg::msg::dds_::IMUState_;

inline constexpr const char* kLowStateTopic = "rt/lowstate";
inline constexpr const char* kTorsoImuTopic = "rt/secondary_imu";
inline constexpr std::uint8_t kModeMachine = 10;  // G1 23-DoF, model g1_23dof_mode_10
inline constexpr std::uint8_t kModePr = 0;        // ankles in pitch / roll coordinates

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

enum class Reject { None, Crc, NotFinite, Quaternion, ModeMachine, ModePr, Count };
const char* to_string(Reject reason);

// Checks a message completely and converts it. `state` is written only if the result is Reject::None.
// Order: CRC, machine type, PR mode, every float of all 35 slots finite, quaternion norm 0.9 .. 1.1.
Reject decode(const LowStateMsg& message, RobotState& state);

struct TorsoImu {
  std::int64_t received_ns = 0;  // 0 = never
  std::array<float, 4> quaternion{};
};

struct MessageCounters {  // since the start
  std::uint32_t accepted = 0;
  std::array<std::uint32_t, static_cast<std::size_t>(Reject::Count)> rejected{};
  std::uint32_t rejected_total() const;
};

// What the control loop gets from one read.
struct StateSnapshot {
  RobotState state;              // newest valid LowState
  std::int64_t received_ns = 0;  // when it arrived; 0 = none yet
  TorsoImu torso;                // newest torso IMU message, not used for control
  MessageCounters counters;
  // Events since the previous read. They are remembered here because a 100 Hz loop would otherwise miss those that
  // are over before it looks.
  int reject_streak = 0;           // most rejected messages in a row
  Reject last_reject = Reject::None;  // reason of the newest rejected message, kept until the next one
  std::int64_t longest_gap_ns = 0;  // longest time between two valid messages
  bool wrong_mode = false;          // a message with correct CRC came from another machine type or PR mode
  bool stop_chord = false;          // L2 + B was or is pressed on the remote
};

// Receives LowState and keeps the newest valid sample. Callbacks run in SDK threads; read() returns a copy.
class StateReader {
 public:
  void start();  // subscribes; the network must be open. The reader must never be destroyed afterwards

  // Returns the newest sample with the events since the previous read, and clears the events.
  StateSnapshot read();

  void receive(const LowStateMsg& message);  // the LowState callback; tests call it directly

 private:
  std::mutex mutex_;  // protects everything below except the subscribers
  StateSnapshot latest_;
  int current_streak_ = 0;

  unitree::robot::ChannelSubscriber<LowStateMsg> state_subscriber_{kLowStateTopic};
  unitree::robot::ChannelSubscriber<ImuMsg> torso_subscriber_{kTorsoImuTopic};
};

}  // namespace g1

#endif  // G1_IO_HPP
