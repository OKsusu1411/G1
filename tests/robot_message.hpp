// A valid LowState message as the robot would send it: upright, joints at the given positions, mode_machine 4.
#ifndef G1_ROBOT_MESSAGE_HPP
#define G1_ROBOT_MESSAGE_HPP

#include <cstring>

#include "g1_23dof/gamepad.hpp"
#include "g1_23dof/io.hpp"

inline constexpr std::uint8_t kRobotModeMachine = 4;  // what the G1 23-DoF reports

inline void seal(g1::LowStateMsg& message) { message.crc(g1::message_crc(message)); }

inline g1::LowStateMsg robot_message(std::uint32_t tick, const g1::JointArray& q = {}) {
  g1::LowStateMsg message;
  message.mode_machine(kRobotModeMachine);
  message.tick(tick);
  message.imu_state().quaternion() = {1, 0, 0, 0};
  for (int i = 0; i < g1::kJoints; ++i) {
    auto& motor = message.motor_state()[static_cast<std::size_t>(g1::kJointSlots[i])];
    motor.mode(1);
    motor.q(q[i]);
  }
  seal(message);
  return message;
}

// What the gamepad sends with these buttons held, e.g. {Button::L2, Button::F1, Button::B}. Sticks: right and forward positive.
inline std::array<std::uint8_t, 40> gamepad_packet(std::initializer_list<g1::Button> buttons, float left_y = 0,
                                                   float right_x = 0) {
  std::uint16_t bits = 0;
  for (g1::Button button : buttons) bits = static_cast<std::uint16_t>(bits | (1U << static_cast<int>(button)));
  std::array<std::uint8_t, 40> packet{};
  std::memcpy(packet.data() + 2, &bits, sizeof bits);
  std::memcpy(packet.data() + 8, &right_x, sizeof right_x);
  std::memcpy(packet.data() + 20, &left_y, sizeof left_y);
  return packet;
}

#endif  // G1_ROBOT_MESSAGE_HPP
