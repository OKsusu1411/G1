#include "options.hpp"

#include <stdexcept>

namespace g1 {

const char* const kUsage =
    "g1_ctrl --mode sim [--entry passive|rl] [--command VX,VY,WZ] [--config FILE] [--log FILE]\n"
    "g1_ctrl --mode hw --network INTERFACE [--command VX,VY,WZ] [--config FILE] [--log FILE]\n"
    "  --mode sim   simulator on this computer: DDS domain 1 on lo, fixed\n"
    "  --mode hw    THE ROBOT: DDS domain 0 on INTERFACE. Asks for confirmation. Operated by a person only\n"
    "  --entry rl   the arm key starts the policy directly (simulation only)\n"
    "  --command    start velocity [m/s, m/s, rad/s], default 0,0,0\n"
    "  --log        every control cycle as a CSV line; the file must not exist\n";

Options parse_options(const std::vector<std::string>& arguments, const std::string& default_config) {
  Options options;
  options.config = default_config;
  std::string mode;
  for (std::size_t i = 0; i < arguments.size(); i += 2) {
    const std::string& name = arguments[i];
    const std::string value = i + 1 < arguments.size() ? arguments[i + 1] : "";
    if (value.empty()) throw std::runtime_error("missing value for " + name);
    if (name == "--mode") {
      mode = value;
    } else if (name == "--network") {
      options.network = value;
    } else if (name == "--config") {
      options.config = value;
    } else if (name == "--command") {
      options.velocity = value;
    } else if (name == "--log") {
      options.log_file = value;
    } else if (name == "--entry") {
      if (value != "passive" && value != "rl") throw std::runtime_error("--entry must be passive or rl");
      options.arm_into_rl = value == "rl";
    } else {
      throw std::runtime_error("unknown option " + name);
    }
  }
  if (mode != "sim" && mode != "hw") throw std::runtime_error("--mode sim or --mode hw is required");
  options.hardware = mode == "hw";
  if (options.hardware && options.network.empty()) throw std::runtime_error("--mode hw requires --network INTERFACE");
  if (options.hardware && options.arm_into_rl) throw std::runtime_error("--entry rl is possible in simulation only");
  if (!options.hardware && !options.network.empty()) {
    throw std::runtime_error("--network is not accepted in simulation (always domain 1 on lo)");
  }
  return options;
}

bool operator_confirms_hardware(std::istream& input, bool input_is_terminal) {
  if (!input_is_terminal) return false;
  std::string line;
  return std::getline(input, line) && line == "HARDWARE";
}

}  // namespace g1
