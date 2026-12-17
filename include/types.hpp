// Data shared by all modules. Everything here is in joint space: 23 joints in the order of kJointNames.
// SDK motor slots exist only in io.cpp and command_publisher.cpp.
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>

namespace g1 {

inline constexpr int kJoints = 23;      // actuated joints of the G1 23-DoF
inline constexpr int kMotorSlots = 35;  // motor entries of an HG LowState / LowCmd message

// SDK motor slot of every joint: left leg, right leg, waist yaw, left arm, right arm. Compiled in, so that no edit of
// the configuration file can send the command of one joint to another motor.
inline constexpr std::array<int, kJoints> kJointSlots = {
    0,  1,  2,  3,  4,  5,   // left hip pitch, roll, yaw, knee, ankle pitch, ankle roll
    6,  7,  8,  9,  10, 11,  // right leg, same order
    12,                      // waist yaw
    15, 16, 17, 18, 19,      // left shoulder pitch, roll, yaw, elbow, wrist roll
    22, 23, 24, 25, 26,      // right arm, same order
};

// Names of the joints in the same order. The arrays of the configuration file have this order too.
inline constexpr std::array<const char*, kJoints> kJointNames = {
    "left_hip_pitch_joint",  "left_hip_roll_joint",  "left_hip_yaw_joint",
    "left_knee_joint",       "left_ankle_pitch_joint",  "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint",      "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint",
    "left_shoulder_pitch_joint",  "left_shoulder_roll_joint",  "left_shoulder_yaw_joint",
    "left_elbow_joint",           "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint",          "right_wrist_roll_joint",
};

using JointArray = std::array<float, kJoints>;

// Monotonic time in nanoseconds (std::chrono::steady_clock).
inline std::int64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

inline constexpr std::int64_t kNeverExpires = std::numeric_limits<std::int64_t>::max();

// Measurements of one LowState message.
struct RobotState {
  std::uint32_t tick = 0;            // counter of the robot, 1 ms per count
  JointArray q{};                    // joint position [rad], measured
  JointArray dq{};                   // joint velocity [rad/s], measured
  JointArray tau_est{};              // joint torque [N m], ESTIMATED by the motor firmware
  std::array<std::uint32_t, kJoints> motor_error{};  // motor status word, 0 = no error
  std::array<std::int16_t, kJoints> winding_temp{};  // [deg C]
  std::array<float, 4> quaternion{};  // pelvis IMU (w, x, y, z), rotates pelvis vectors into the world frame
  std::array<float, 3> gyro{};        // pelvis angular velocity in the pelvis frame [rad/s]
  std::array<float, 3> acc{};         // pelvis acceleration in the pelvis frame [m/s^2]
  std::array<std::uint8_t, 40> remote{};  // raw packet of the wireless remote, see gamepad.hpp
};

// Velocity command of the operator in the pelvis frame.
struct VelocityCommand {
  float vx = 0;  // forward [m/s]
  float vy = 0;  // left [m/s]
  float wz = 0;  // turn rate, positive = left [rad/s]
};

// Gravity direction in the pelvis frame, (0, 0, -1) when upright. Quaternion (w, x, y, z) of any length > 0.
inline std::array<double, 3> projected_gravity(const std::array<float, 4>& quaternion) {
  double w = quaternion[0], x = quaternion[1], y = quaternion[2], z = quaternion[3];
  const double norm = std::sqrt(w * w + x * x + y * y + z * z);
  w /= norm;
  x /= norm;
  y /= norm;
  z /= norm;
  return {-2 * (x * z - w * y), -2 * (y * z + w * x), -(1 - 2 * (x * x + y * y))};
}

// Angle between the pelvis z axis and the vertical [rad], 0 .. pi.
inline double tilt(const std::array<float, 4>& quaternion) {
  return std::acos(std::clamp(-projected_gravity(quaternion)[2], -1.0, 1.0));
}

}  // namespace g1
