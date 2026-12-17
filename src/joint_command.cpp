#include "joint_command.hpp"

#include <algorithm>

namespace g1 {
namespace {

JointCommand with_training_gains(const Config& config) {
  JointCommand command;
  for (int i = 0; i < kJoints; ++i) {
    command.kp[i] = static_cast<float>(config.joints[i].kp);
    command.kd[i] = static_cast<float>(config.joints[i].kd);
  }
  return command;
}

}  // namespace

JointCommand make_passive_command(const Config& config) {
  JointCommand command;
  command.kd.fill(static_cast<float>(config.fsm.passive_kd));
  return command;
}

JointCommand make_fixstand_command(const Config& config, const JointArray& start_q, double progress) {
  JointCommand command = with_training_gains(config);
  const double p = std::clamp(progress, 0.0, 1.0);
  for (int i = 0; i < kJoints; ++i) {
    command.q[i] = static_cast<float>((1 - p) * start_q[i] + p * config.joints[i].q_default);
  }
  return command;
}

JointCommand make_policy_command(const Config& config, const JointArray& q_target) {
  JointCommand command = with_training_gains(config);
  command.q = q_target;
  return command;
}

}  // namespace g1
