// g1_ctrl: onboard controller for the Unitree G1 23-DoF. All settings are in config/g1_23dof.yaml.
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <exception>
#include <iostream>
#include <vector>

#include "g1_23dof/config.hpp"
#include "g1_23dof/controller.hpp"
#include "g1_23dof/gamepad.hpp"
#include "g1_23dof/io.hpp"
#include "g1_23dof/policy.hpp"

namespace {

g1::Controller* running_controller = nullptr;  // for the signal handler; set before the handler is installed

// Exit codes: 0 finished as requested, 1 error (also: control not given back to the robot), 3 authority over the motors
// lost.
int run() {
  // 1. Everything that can fail without a robot: configuration, policy file, first (slow) inference.
  const g1::Config config = g1::load_config(G1_CONFIG_FILE);
  g1::OnnxRunner onnx(config);
  // The controller is never destroyed: SDK callbacks use it until the process is gone.
  auto& controller = *new g1::Controller(
      config, [&onnx](const std::vector<float>& observation) { return onnx.run(observation); });
  std::printf("g1_ctrl: policy %s\n", config.policy_path.c_str());

  // 2. Open the network. The robot only after a person at the terminal has confirmed it.
  if (config.hardware) {
    std::printf("g1_ctrl: THIS CONTROLS THE ROBOT on interface %s, DDS domain %d.\n"
                "The robot must be supported, and a stop that does not depend on this program must be in reach.\n"
                "It releases the robot's own motion controller: the robot goes limp.\n"
                "If the start checks pass, it moves the joints to the default pose (FixStand) by itself after 2 s.\n"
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
  running_controller = &controller;
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) {
    std::signal(signal, [](int) { running_controller->request_exit(); });
  }
  std::signal(SIGPIPE, SIG_IGN);  // a closed terminal must not kill a controller that holds the robot

  // 4. Start checks; in hardware mode the release of the robot's motion service comes between two rounds of them. They
  //    throw if this program must not command the motors; then nothing has been sent.
  std::printf("g1_ctrl: %s, nothing is sent yet\n",
              config.hardware ? "HARDWARE mode, start checks 2 s, release of the motion service, start checks 2 s"
                              : "simulation mode, start checks for 2 s");
  std::fflush(stdout);
  controller.start();

  // 5. Control until exit or loss of authority, beginning with FixStand (Passive if the robot lies, hardware mode).
  std::printf("%s\n", g1::kGamepadHelp);
  std::fflush(stdout);
  controller.run();

  // 6. Nothing is sent any more. Hardware mode, normal end: control back to the robot's motion service, in damping.
  //    Printed only afterwards, because writing to a stalled terminal can block.
  std::string returned;
  bool return_failed = false;
  try {
    returned = controller.return_control();
  } catch (const std::exception& error) {
    returned = error.what();
    return_failed = true;
  }
  std::printf("%s", controller.report().c_str());
  if (return_failed) {
    std::printf("g1_ctrl: CONTROL NOT RETURNED: %s.\n"
                "No other mode was selected and no LowCmd is sent: the robot may be limp or in an unknown state of its\n"
                "own controller. Recover by hand with the robot's own procedure.\n",
                returned.c_str());
    return 1;
  }
  std::printf("g1_ctrl: %s\n", returned.c_str());
  return controller.lost_authority() ? 3 : 0;
}

}  // namespace

int main() {
  int exit_code = 1;
  try {
    exit_code = run();
  } catch (const std::exception& error) {
    std::fprintf(stderr, "g1_ctrl: %s\n", error.what());
  }
  g1::finish_process(exit_code);
}
