// Joint commands for the PD controller inside the motors (motor-side PD):
//   tau_motor = kp * (q - q_measured) + kd * (dq - dq_measured) + tau
// We send q, dq, kp, kd and tau; the torque is computed by the robot, never here. The motor evaluates this law in its
// own loop with its own measurements, also between two of our commands. That is why the gains are part of every
// command, and why Passive is a command too and not the absence of one. What the motors do when commands stop is not
// confirmed.
#ifndef G1_JOINT_COMMAND_HPP
#define G1_JOINT_COMMAND_HPP

#include "config.hpp"
#include "types.hpp"

namespace g1 {

struct JointCommand {
  JointArray q{};    // target position [rad]
  JointArray dq{};   // target velocity [rad/s], always 0
  JointArray kp{};   // stiffness [N m/rad]
  JointArray kd{};   // damping [N m s/rad]
  JointArray tau{};  // feed-forward torque [N m], always 0
};

// Damping only (kp = 0, so q has no effect): tau = -kd * dq_measured. It takes energy out of every motion, whatever the
// pose is. It does not hold the robot up.
JointCommand make_passive_command();

// Straight line from the pose at entry (progress 0) to the default pose (progress 1), with the training gains.
// Brings the joints to the start pose of the policy. There is no balance control: the robot must be supported.
JointCommand make_fixstand_command(const Config& config, const JointArray& start_q, double progress);

// Joint target of the policy with the training gains. The policy makes torque through the distance between target and
// measured position, so a target outside the joint range can be intended. It is not clamped, as in the training.
JointCommand make_policy_command(const Config& config, const JointArray& q_target);

}  // namespace g1

#endif  // G1_JOINT_COMMAND_HPP
