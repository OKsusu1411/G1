// A valid LowState message as the robot would send it: upright, joints at the given positions, mode_machine 10.
#ifndef G1_ROBOT_MESSAGE_HPP
#define G1_ROBOT_MESSAGE_HPP

#include "io.hpp"

inline void seal(g1::LowStateMsg& message) { message.crc(g1::message_crc(message)); }

inline g1::LowStateMsg robot_message(std::uint32_t tick, const g1::JointArray& q = {}) {
  g1::LowStateMsg message;
  message.mode_machine(g1::kModeMachine);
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

#endif  // G1_ROBOT_MESSAGE_HPP
