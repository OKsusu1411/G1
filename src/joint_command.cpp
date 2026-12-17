#include "joint_command.hpp"

#include <algorithm>

namespace g1 {
namespace {

constexpr float kPassiveKd = 3;  // [N m s/rad], every joint. Reviewed safety value

JointCommand with_training_gains(const Config& config) {
  JointCommand command;
  command.kp = config.joint_stiffness;
  command.kd = config.joint_damping;
  return command;
}

}  // namespace

JointCommand make_passive_command() {
  JointCommand command;
  command.kd.fill(kPassiveKd);
  return command;
}

JointCommand make_fixstand_command(const Config& config, const JointArray& start_q, double progress) {
  JointCommand command = with_training_gains(config);
  const double p = std::clamp(progress, 0.0, 1.0);
  for (int i = 0; i < kJoints; ++i) {
    command.q[i] = static_cast<float>((1 - p) * start_q[i] + p * config.default_joint_pos[i]);
  }
  return command;
}

JointCommand make_policy_command(const Config& config, const JointArray& q_target) {
  JointCommand command = with_training_gains(config);
  command.q = q_target;
  return command;
}

}  // namespace g1
