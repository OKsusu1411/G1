#ifndef _PD_CONTROLLER_H
#define _PD_CONTROLLER_H

#include "io.hpp"
#include <yaml-cpp/yaml.h>


namespace g1 {

using PolicyAction = std::array<float, joint_count>;

// struct PdConfig {
//   float action_scale = 0.0F;
//   std::array<float, joint_count> natural_joint_pos{};
//   std::array<float, joint_count> joint_p_gain{};
//   std::array<float, joint_count> joint_d_gain{};
// };

unitree_hg::msg::dds_::LowCmd_ make_pd_command(const YAML::Node& config config,
                                               const PolicyAction& action,
                                               const JointState& state);

}  // namespace g1

#endif  // _PD_CONTROLLER_H
