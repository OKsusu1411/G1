// g1_ctrl: onboard controller for the Unitree G1 23-DoF. Checks everything that can be checked, opens the network,
// and runs the control loop in this thread.
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "config.hpp"
#include "controller.hpp"
#include "io.hpp"
#include "operator_input.hpp"
#include "options.hpp"
#include "policy.hpp"

namespace {

g1::OperatorInput* operator_input = nullptr;  // for the signal handler; set before the handler is installed

// Exit codes: 0 finished as requested, 1 error, 2 wrong command line, 3 authority over the motors lost.
int run(const g1::Options& options) {
  const g1::Config config = g1::load_config(options.config);
  const YAML::Node training = g1::load_yaml(config.training_export_path);  // JSON is valid YAML
  const auto differences = g1::differences_from_training(config, training);
  for (const auto& difference : differences) {
    std::printf("g1_ctrl: configuration differs from the training of the policy: %s\n", difference.c_str());
  }
  if (options.hardware && !differences.empty()) {
    std::printf("g1_ctrl: hardware mode refused\n");
    return 1;
  }
  g1::OnnxRunner onnx(config, training);  // refuses a file that is not the one of the training export
  auto& input = *new g1::OperatorInput(config, options.velocity);

  g1::ControllerOptions controller_options;
  controller_options.hardware = options.hardware;
  controller_options.arm_into_rl = options.arm_into_rl;
  controller_options.log_file = options.log_file;
  // Never destroyed, see controller.hpp.
  auto& controller = *new g1::Controller(
      config, controller_options, [&onnx](const std::vector<float>& observation) { return onnx.run(observation); },
      input);

  std::printf("g1_ctrl: policy %s\n", onnx.file_hash().c_str());
  if (options.hardware) {
    std::printf("g1_ctrl: THIS CONTROLS THE ROBOT on interface %s, DDS domain %d.\n"
                "The robot must be supported, and a stop that does not depend on this program must be in reach.\n"
                "Type HARDWARE to go on: ",
                options.network.c_str(), g1::kHardwareDomain);
    std::fflush(stdout);
    if (!g1::operator_confirms_hardware(std::cin, isatty(STDIN_FILENO) != 0)) {
      std::printf("\ng1_ctrl: not confirmed at a terminal, nothing was started\n");
      return 1;
    }
    g1::open_hardware_network(options.network);
  } else {
    g1::open_simulation_network();
  }

  operator_input = &input;
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) {
    std::signal(signal, [](int) { operator_input->request_exit(); });  // damping, then the end
  }
  std::signal(SIGPIPE, SIG_IGN);  // a closed terminal must not kill a controller that holds the robot

  std::printf("g1_ctrl: %s mode, IDLE: nothing is sent before the arm key\n%s\n",
              options.hardware ? "HARDWARE" : "simulation", g1::OperatorInput::help());
  std::fflush(stdout);
  controller.start();
  input.start_keyboard();
  controller.run();
  input.stop_keyboard();
  std::printf("%s", controller.report().c_str());
  return controller.lost_authority() ? 3 : 0;
}

}  // namespace

int main(int argc, char** argv) {
  g1::Options options;
  try {
    options = g1::parse_options({argv + 1, argv + argc}, G1_DEFAULT_CONFIG);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "g1_ctrl: %s\n%s", error.what(), g1::kUsage);
    return 2;
  }
  int exit_code = 1;
  try {
    exit_code = run(options);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "g1_ctrl: %s\n", error.what());
  }
  g1::finish_process(exit_code);
}
