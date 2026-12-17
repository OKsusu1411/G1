// g1_ctrl: onboard controller for the Unitree G1 23-DoF. All settings are in config/g1_23dof.yaml.
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <exception>
#include <iostream>
#include <vector>

#include "config.hpp"
#include "controller.hpp"
#include "io.hpp"
#include "operator_input.hpp"
#include "policy.hpp"

namespace {

g1::OperatorInput* operator_input = nullptr;  // for the signal handler; set before the handler is installed

// Exit codes: 0 finished as requested, 1 error, 3 authority over the motors lost.
int run() {
  // 1. Everything that can fail without a robot: configuration, policy file, first (slow) inference.
  const g1::Config config = g1::load_config(G1_CONFIG_FILE);
  g1::OnnxRunner onnx(config);
  // Input and controller are never destroyed: threads and SDK callbacks use them until the process is gone.
  auto& input = *new g1::OperatorInput(config);
  auto& controller = *new g1::Controller(
      config, [&onnx](const std::vector<float>& observation) { return onnx.run(observation); }, input);
  std::printf("g1_ctrl: policy %s\n", config.policy_path.c_str());

  // 2. Open the network. The robot only after a person at the terminal has confirmed it.
  if (config.hardware) {
    std::printf("g1_ctrl: THIS CONTROLS THE ROBOT on interface %s, DDS domain %d.\n"
                "The robot must be supported, and a stop that does not depend on this program must be in reach.\n"
                "If the start checks pass, it begins to send damping commands by itself after 2 s.\n"
                "Type HARDWARE to go on: ",
                config.network_interface.c_str(), g1::kHardwareDomain);
    std::fflush(stdout);
    if (!g1::operator_confirms_hardware(std::cin, isatty(STDIN_FILENO) != 0)) {
      std::printf("\ng1_ctrl: not confirmed at a terminal, nothing was started\n");
      return 1;
    }
    g1::open_hardware_network(config.network_interface);
  } else {
    g1::open_simulation_network();
  }

  // 3. From here on Ctrl-C and a closed terminal end the program in order: with damping once it controls the motors.
  operator_input = &input;
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) {
    std::signal(signal, [](int) { operator_input->request_exit(); });
  }
  std::signal(SIGPIPE, SIG_IGN);  // a closed terminal must not kill a controller that holds the robot

  // 4. Start checks. They throw if this program must not command the motors; then nothing has been sent.
  input.start_keyboard();  // before the checks: a stop or exit typed meanwhile prevents the start
  std::printf("g1_ctrl: %s mode, start checks for 2 s, nothing is sent yet\n",
              config.hardware ? "HARDWARE" : "simulation");
  std::fflush(stdout);
  controller.start();

  // 5. Control until exit or loss of authority, beginning with damping in Passive.
  std::printf("%s\n", g1::kKeyHelp);
  std::fflush(stdout);
  controller.run();

  input.restore_terminal();
  std::printf("%s", controller.report().c_str());
  return controller.lost_authority() ? 3 : 0;
}

}  // namespace

int main() {
  int exit_code = 1;
  try {
    exit_code = run();
  } catch (const std::exception& error) {
    if (operator_input != nullptr) operator_input->restore_terminal();
    std::fprintf(stderr, "g1_ctrl: %s\n", error.what());
  }
  g1::finish_process(exit_code);
}
