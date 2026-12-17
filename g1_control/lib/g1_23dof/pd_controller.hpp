#ifndef _PD_CONTROLLER_H
#define _PD_CONTROLLER_H

#include "io.hpp"
#include <yaml-cpp/yaml.h>


namespace g1 {

using PolicyAction = std::array<float, joint_count>;

unitree_hg::msg::dds_::LowCmd_ make_pd_command(const YAML::Node& config,
                                             const PolicyAction& action,
                                             const JointState& state);

}  // namespace g1

#endif  // _PD_CONTROLLER_H
