#include "io.hpp"
#include "gamepad.hpp"

#include <unitree/dds_wrapper/common/crc.h>

#include <cmath>
#include <cstring>
#include <functional>

namespace {

constexpr std::uint8_t command_mode_machine = 10;
constexpr std::chrono::milliseconds max_command_state_age(100);

constexpr std::uint8_t mode_machine_23dof_rev1 = 4;
constexpr std::uint8_t pitch_roll_mode = 0;

// Map compact joint indices to SDK slots in PR mode.
// Ankle pitch/roll slots are 4/5 on the left and 10/11 on the right.
constexpr std::array<std::size_t, g1::joint_count> joint_slots = {
    0, 1, 2, 3, 4, 5,
    6, 7, 8, 9, 10, 11,
    12,
    15, 16, 17, 18, 19,
    22, 23, 24, 25, 26,
};

// Check the packet layout used by the existing gamepad header.
static_assert(sizeof(RockerBtnDataStruct) == 40, "Expected a 40-byte remote packet");
static_assert(sizeof(float) == 4, "Expected 32-bit gamepad axes");

}  // namespace

// Open the state subscribers and optionally the motor command publisher.
g1::Io::Io(const char* network_interface, bool enable_motor_commands)
    : motor_commands_enabled_(enable_motor_commands),
      lowcmd_publisher_("rt/lowcmd"),
      lowstate_subscriber_("rt/lowstate"),
      torso_imu_subscriber_("rt/secondary_imu") {
  unitree::robot::ChannelFactory::Instance()->Init(0, network_interface);
  lowstate_subscriber_.InitChannel(
      std::bind(&g1::Io::receive_low_state, this, std::placeholders::_1));
  torso_imu_subscriber_.InitChannel(
      std::bind(&g1::Io::receive_torso_imu, this, std::placeholders::_1));
  if (motor_commands_enabled_) {
    lowcmd_publisher_.InitChannel();
  }
}

// Save the latest DDS message before the callback returns.
void g1::Io::receive_low_state(const void* message) {
  const unitree_hg::msg::dds_::LowState_& state =
      *static_cast<const unitree_hg::msg::dds_::LowState_*>(message);
  std::lock_guard<std::mutex> lock(receive_mutex_);
  latest_lowstate_ = state;
  latest_lowstate_received_ = std::chrono::steady_clock::now();
  has_new_lowstate_ = true;
}

// Save the standalone torso IMU and its receive time.
void g1::Io::receive_torso_imu(const void* message) {
  const unitree_hg::msg::dds_::IMUState_& imu =
      *static_cast<const unitree_hg::msg::dds_::IMUState_*>(message);
  std::lock_guard<std::mutex> lock(receive_mutex_);
  latest_torso_imu_.imu = imu;
  latest_torso_imu_.received = std::chrono::steady_clock::now();
  has_new_torso_imu_ = true;
}

// Refresh the snapshots and extract motor, joint and gamepad data.
bool g1::Io::update() {
  {
    std::lock_guard<std::mutex> lock(receive_mutex_);
    if (has_new_torso_imu_) {
      torso_imu_ = latest_torso_imu_;
      has_torso_imu_ = true;
      has_new_torso_imu_ = false;
    }
    if (!has_new_lowstate_) {
      return false;
    }
    lowstate_ = latest_lowstate_;
    has_new_lowstate_ = false;
  }

  // Extract fields after releasing the callback mutex.
  read_motors();
  read_joint_state();
  read_gamepad();
  return true;
}

// Separate each motor field into an array indexed by SDK slot.
void g1::Io::read_motors() {
  const std::array<unitree_hg::msg::dds_::MotorState_, g1::motor_slots>& raw_motors =
      lowstate_.motor_state();
  for (std::size_t index = 0; index < raw_motors.size(); ++index) {
    const unitree_hg::msg::dds_::MotorState_& motor = raw_motors[index];
    motors_.mode[index] = motor.mode();
    motors_.q[index] = motor.q();
    motors_.dq[index] = motor.dq();
    motors_.ddq[index] = motor.ddq();
    motors_.tau_est[index] = motor.tau_est();
    motors_.temperature[index] = motor.temperature();
    motors_.voltage[index] = motor.vol();
    motors_.sensor[index] = motor.sensor();
    motors_.state[index] = motor.motorstate();
    motors_.reserve[index] = motor.reserve();
  }
}

// Pack finite pitch/roll feedback into the 23-joint snapshot.
void g1::Io::read_joint_state() {
  has_joint_state_ = false;
  if (lowstate_.mode_machine() != mode_machine_23dof_rev1 ||
      lowstate_.mode_pr() != pitch_roll_mode) {
    return;
  }

  g1::JointState state{};
  for (std::size_t joint = 0; joint < joint_slots.size(); ++joint) {
    const std::size_t slot = joint_slots[joint];
    const float q = motors_.q[slot];
    const float dq = motors_.dq[slot];
    if (!std::isfinite(q) || !std::isfinite(dq)) {
      return;
    }
    state.q[joint] = q;
    state.dq[joint] = dq;
  }

  joint_state_ = state;
  has_joint_state_ = true;
}

// Decode raw gamepad buttons and axes from the snapshot.
void g1::Io::read_gamepad() {
  const std::array<std::uint8_t, 40>& bytes = lowstate_.wireless_remote();
  const std::size_t buttons_offset = offsetof(RockerBtnDataStruct, btn);
  const unsigned int buttons = static_cast<unsigned int>(bytes[buttons_offset]) |
      (static_cast<unsigned int>(bytes[buttons_offset + 1]) << 8);

  // Decode the 16 buttons in protocol bit order.
  for (std::size_t index = 0; index < gamepad_.buttons.size(); ++index) {
    gamepad_.buttons[index] = (buttons & (1U << index)) != 0;
  }

  // Copy the raw float bytes using the offsets in the existing packet layout.
  std::memcpy(&gamepad_.lx, bytes.data() + offsetof(RockerBtnDataStruct, lx), sizeof(gamepad_.lx));
  std::memcpy(&gamepad_.rx, bytes.data() + offsetof(RockerBtnDataStruct, rx), sizeof(gamepad_.rx));
  std::memcpy(&gamepad_.ry, bytes.data() + offsetof(RockerBtnDataStruct, ry), sizeof(gamepad_.ry));
  std::memcpy(&gamepad_.l2, bytes.data() + offsetof(RockerBtnDataStruct, l2), sizeof(gamepad_.l2));
  std::memcpy(&gamepad_.ly, bytes.data() + offsetof(RockerBtnDataStruct, ly), sizeof(gamepad_.ly));
}

// Return the complete LowState snapshot.
const unitree_hg::msg::dds_::LowState_& g1::Io::get_low_state() const {
  return lowstate_;
}

// Return the pelvis IMU quaternion in w, x, y, z order.
const std::array<float, 4>& g1::Io::get_quaternion() const {
  return lowstate_.imu_state().quaternion();
}

// Return the pelvis IMU angular velocity in radians per second.
const std::array<float, 3>& g1::Io::get_gyroscope() const {
  return lowstate_.imu_state().gyroscope();
}

// Return the pelvis IMU acceleration in meters per second squared.
const std::array<float, 3>& g1::Io::get_accelerometer() const {
  return lowstate_.imu_state().accelerometer();
}

// Return the pelvis IMU roll, pitch and yaw in radians.
const std::array<float, 3>& g1::Io::get_rpy() const {
  return lowstate_.imu_state().rpy();
}

// Return the separated motor fields.
const g1::MotorData& g1::Io::get_motors() const {
  return motors_;
}

// Return joint position for every SDK motor slot.
const std::array<float, g1::motor_slots>& g1::Io::get_q() const {
  return motors_.q;
}

// Return joint velocity for every SDK motor slot.
const std::array<float, g1::motor_slots>& g1::Io::get_dq() const {
  return motors_.dq;
}

// Return joint acceleration for every SDK motor slot.
const std::array<float, g1::motor_slots>& g1::Io::get_ddq() const {
  return motors_.ddq;
}

// Return estimated torque for every SDK motor slot.
const std::array<float, g1::motor_slots>& g1::Io::get_tau_est() const {
  return motors_.tau_est;
}

// Return the latest consumed joint snapshot when its PR feedback is valid.
const g1::JointState* g1::Io::get_joint_state() const {
  return has_joint_state_ ? &joint_state_ : nullptr;
}

// Return the raw gamepad fields from the same LowState snapshot.
const g1::GamepadData& g1::Io::get_gamepad() const {
  return gamepad_;
}

// Return the torso IMU snapshot once its first sample has arrived.
const g1::TorsoImuData* g1::Io::get_torso_imu() const {
  return has_torso_imu_ ? &torso_imu_ : nullptr;
}

// Publish one validated G1 mode-10 command with the SDK CRC.
bool g1::Io::write_motor_command(const unitree_hg::msg::dds_::LowCmd_& command) {
  if (!motor_commands_enabled_ || command.mode_machine() != command_mode_machine ||
      command.mode_pr() > 1) {
    return false;
  }

  // Fill only the command fields for active G1 23DOF slots.
  unitree_hg::msg::dds_::LowCmd_ packet{};
  packet.mode_machine() = command_mode_machine;
  packet.mode_pr() = command.mode_pr();
  for (std::size_t index = 0; index < g1::motor_slots; ++index) {
    const unitree_hg::msg::dds_::MotorCmd_& input = command.motor_cmd()[index];
    if (input.mode() == 0) {
      continue;
    }
    const bool active_slot = index <= 12 || (index >= 15 && index <= 19) ||
                             (index >= 22 && index <= 26);
    if (!active_slot || input.mode() != 1 || !std::isfinite(input.q()) ||
        !std::isfinite(input.dq()) || !std::isfinite(input.tau()) ||
        !std::isfinite(input.kp()) || !std::isfinite(input.kd())) {
      return false;
    }

    unitree_hg::msg::dds_::MotorCmd_& motor = packet.motor_cmd()[index];
    motor.mode() = input.mode();
    motor.q() = input.q();
    motor.dq() = input.dq();
    motor.tau() = input.tau();
    motor.kp() = input.kp();
    motor.kd() = input.kd();
  }

  // Compute the SDK checksum from aligned words, excluding the CRC field.
  static_assert(sizeof(packet) % sizeof(std::uint32_t) == 0, "Expected word-aligned LowCmd");
  std::array<std::uint32_t, sizeof(packet) / sizeof(std::uint32_t) - 1> words{};
  std::memcpy(words.data(), &packet, sizeof(packet) - sizeof(packet.crc()));
  packet.crc() = ::crc32_core(words.data(), static_cast<std::uint32_t>(words.size()));

  // Check recent feedback immediately before writing the command.
  {
    std::lock_guard<std::mutex> lock(receive_mutex_);
    if (latest_lowstate_.mode_machine() != command_mode_machine ||
        std::chrono::steady_clock::now() - latest_lowstate_received_ >= max_command_state_age) {
      return false;
    }
  }
  return lowcmd_publisher_.Write(packet);
}
