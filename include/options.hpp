// Command line of g1_ctrl, and the question that hardware mode asks before it opens the network.
#pragma once

#include <istream>
#include <string>
#include <vector>

namespace g1 {

struct Options {
  bool hardware = false;
  std::string network;             // hardware only: name of the network interface to the robot
  std::string config;              // path of the YAML file
  std::string velocity = "0,0,0";  // start command vx,vy,wz
  std::string log_file;            // empty = no file
  bool arm_into_rl = false;        // simulation only
};

extern const char* const kUsage;

// Throws std::runtime_error for every unknown, incomplete or forbidden combination.
Options parse_options(const std::vector<std::string>& arguments, const std::string& default_config);

// Asks the operator to type HARDWARE. Returns true only for exactly this line, typed at a terminal. This guards
// against accidents; that only a person answers is a rule of operation, not something a program can check.
bool operator_confirms_hardware(std::istream& input, bool input_is_terminal);

}  // namespace g1
