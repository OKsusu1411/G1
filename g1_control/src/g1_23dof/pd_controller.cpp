#include "pd_controller.hpp"
#include "yaml_handler.hpp"

#include <cmath>
#include <stdexcept>

unitree_hg::msg::dds_::LowCmd_ g1::make_pd_command(const YAML::Node& config,
                                                 const PolicyAction& action,
                                                 const JointState& state) {
  float action_scale{};
  std::array<float, joint_count> natural_joint_pos{};
  std::array<float, joint_count> joint_p_gain{};
  std::array<float, joint_count> joint_d_gain{};
  load_setting(action_scale, config, "action_scale");
  load_setting(natural_joint_pos, config, "natural_joint_pos");
  load_setting(joint_p_gain, config, "joint_p_gain");
  load_setting(joint_d_gain, config, "joint_d_gain");

  unitree_hg::msg::dds_::LowCmd_ command{};
  command.mode_pr() = 0;  // Pitch/roll joint coordinates.
  for (std::size_t joint = 0; joint < action.size(); ++joint) {
    const float q_ref = action[joint] * action_scale + natural_joint_pos[joint];
    const float torque = joint_p_gain[joint] * (q_ref - state.q[joint]) -
                         joint_d_gain[joint] * state.dq[joint];
    if (!std::isfinite(q_ref) || !std::isfinite(torque)) {
      throw std::runtime_error("Non-finite PD reference or torque");
    }
    auto& motor = command.motor_cmd()[joint_slots[joint]];
    motor.mode() = 1;
    motor.tau() = torque;
  }
  return command;
}
