#ifndef _IO_H
#define _IO_H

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

namespace YAML {
class Node;
}

namespace g1 {

constexpr std::size_t motor_slots = 35;
constexpr std::size_t joint_count = 23;

// Map compact PR joint indices to Unitree SDK motor slots.
inline constexpr std::array<std::size_t, joint_count> joint_slots = {
    0, 1, 2, 3, 4, 5,
    6, 7, 8, 9, 10, 11,
    12,
    15, 16, 17, 18, 19,
    22, 23, 24, 25, 26,
};

constexpr std::size_t gamepad_buttons = 16;

// Store each motor field in SDK slot order.
struct MotorData {
  std::array<std::uint8_t, motor_slots> mode{};
  std::array<float, motor_slots> q{};
  std::array<float, motor_slots> dq{};
  std::array<float, motor_slots> ddq{};
  std::array<float, motor_slots> tau_est{};
  std::array<std::array<std::int16_t, 2>, motor_slots> temperature{};
  std::array<float, motor_slots> voltage{};
  std::array<std::array<std::uint32_t, 2>, motor_slots> sensor{};
  std::array<std::uint32_t, motor_slots> state{};
  std::array<std::array<std::uint32_t, 4>, motor_slots> reserve{};
};

// Store pitch/roll joint feedback in compact G1 23DOF order.
struct JointState {
  std::array<float, g1::joint_count> q{};   // rad
  std::array<float, g1::joint_count> dq{};  // rad/s
};

// Store the raw buttons and axes decoded from LowState.
struct GamepadData {
  std::array<bool, gamepad_buttons> buttons{};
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
  explicit Io(const YAML::Node& config);

  // Refresh received data and report whether a new LowState was read.
  bool update();

  // Read the snapshot fields on the same thread that calls update.
  const unitree_hg::msg::dds_::LowState_& get_low_state() const;
  const std::array<float, 4>& get_quaternion() const;
  const std::array<float, 3>& get_gyroscope() const;
  const std::array<float, 3>& get_accelerometer() const;
  const std::array<float, 3>& get_rpy() const;
  const g1::MotorData& get_motors() const;
  const std::array<float, g1::motor_slots>& get_q() const;
  const std::array<float, g1::motor_slots>& get_dq() const;
  const std::array<float, g1::motor_slots>& get_ddq() const;
  const std::array<float, g1::motor_slots>& get_tau_est() const;
  const g1::JointState* get_joint_state() const;
  const g1::GamepadData& get_gamepad() const;
  const g1::TorsoImuData* get_torso_imu() const;

  // Publish a command using the feedback consumed by update() on this thread.
  bool write_motor_command(const unitree_hg::msg::dds_::LowCmd_& command);

 private:
  void receive_low_state(const void* message);
  void receive_torso_imu(const void* message);
  void read_motors();
  void read_joint_state();
  void read_gamepad();

  // Protect messages shared with the DDS callbacks.
  std::mutex receive_mutex_;             // Mutex for data recieving
  unitree_hg::msg::dds_::LowState_ latest_lowstate_{};
  std::chrono::steady_clock::time_point latest_lowstate_received_{};
  g1::TorsoImuData latest_torso_imu_{};
  bool has_new_lowstate_ = false;
  bool has_new_torso_imu_ = false;

  // Keep the consumer snapshots independent of subsequent DDS callbacks.
  unitree_hg::msg::dds_::LowState_ lowstate_{};
  std::chrono::steady_clock::time_point lowstate_received_{};
  g1::MotorData motors_{};
  g1::JointState joint_state_{};
  bool has_joint_state_ = false;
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

#endif  // _IO_H
