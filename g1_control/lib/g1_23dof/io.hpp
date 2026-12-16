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

namespace g1 {

constexpr std::size_t kMotorSlots = 35;
constexpr std::size_t kJointCount = 23;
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

// Store pitch/roll joint feedback in compact G1 23DOF order.
struct JointState {
  std::array<float, g1::kJointCount> q{};   // rad
  std::array<float, g1::kJointCount> dq{};  // rad/s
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
  const g1::JointState* GetJointState() const;
  const g1::GamepadData& GetGamepad() const;
  const g1::TorsoImuData* GetTorsoImu() const;

  // Publish one caller-supplied command when command output is enabled.
  bool WriteMotorCommand(const unitree_hg::msg::dds_::LowCmd_& command);

 private:
  void ReceiveLowState(const void* message);
  void ReceiveTorsoImu(const void* message);
  void ReadMotors();
  void ReadJointState();
  void ReadGamepad();

  // Protect messages shared with the DDS callbacks.
  std::mutex receive_mutex_;             // Mutex for data recieving
  unitree_hg::msg::dds_::LowState_ latest_lowstate_{};
  std::chrono::steady_clock::time_point latest_lowstate_received_{};
  g1::TorsoImuData latest_torso_imu_{};
  bool has_new_lowstate_ = false;
  bool has_new_torso_imu_ = false;

  // Keep the consumer snapshots independent of subsequent DDS callbacks.
  unitree_hg::msg::dds_::LowState_ lowstate_{};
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
