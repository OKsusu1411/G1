#include "pd_controller.hpp"

#include <cmath>
#include <stdexcept>

unitree_hg::msg::dds_::LowCmd_ g1::make_pd_command(const YAML::Node& config config,
                                                   const PolicyAction& action,
                                                   const JointState& state) {
  unitree_hg::msg::dds_::LowCmd_ command{};
  command.mode_pr() = 0;  // Pitch/roll joint coordinates.
  for (std::size_t joint = 0; joint < action.size(); ++joint) {
    const float q_ref = action[joint] * config.action_scale + config.natural_joint_pos[joint];
    const float torque = config.joint_p_gain[joint] * (q_ref - state.q[joint]) -
                         config.joint_d_gain[joint] * state.dq[joint];
    if (!std::isfinite(q_ref) || !std::isfinite(torque)) {
      throw std::runtime_error("Non-finite PD reference or torque");
    }
    auto& motor = command.motor_cmd()[joint_slots[joint]];
    motor.mode() = 1;
    motor.tau() = torque;
  }
  return command;
}
