// The control loop: one thread, 100 cycles per second, everything in order. See run_cycle() in controller.cpp.
#ifndef G1_CONTROLLER_HPP
#define G1_CONTROLLER_HPP

#include <cstdint>
#include <string>

#include "authority.hpp"
#include "command_publisher.hpp"
#include "config.hpp"
#include "fsm.hpp"
#include "io.hpp"
#include "operator_input.hpp"
#include "policy.hpp"

namespace g1 {

// Descriptor for the messages of the control loop. A pseudo terminal (window, SSH, tmux) or a pipe is opened a second
// time without blocking, so that a write never waits. (O_NONBLOCK on standard output itself would also change it for
// the shell.) Anything else can wait for a disk or the kernel's console: simulation uses it as it is, hardware mode
// refuses to start.
int open_console(bool hardware);

// Must never be destroyed once start() was called: callbacks of the SDK use it. End the program with finish_process().
class Controller {
 public:
  Controller(const Config& config, Policy::Inference inference, OperatorInput& input);

  void start();  // subscribes and opens the command topic; the network must be open. Nothing is sent yet
  void run();    // the control loop; returns when the program should end
  bool lost_authority() const { return fsm_.lost_authority(); }
  std::string report() const;  // counters as text

 private:
  struct PolicyResult {
    JointArray q_target{};
    std::string error;  // empty = the target can be used
  };

  void run_cycle();
  FsmInput read_inputs();
  PolicyResult run_policy(const RobotState& state);
  void check_and_send(const PolicyResult& policy);
  void print_messages();

  const Config config_;
  OperatorInput& input_;
  const int console_;  // file descriptor for messages; never blocks

  StateReader reader_;
  CommandPublisher publisher_;
  MotionServiceMonitor motion_service_;  // hardware only
  Fsm fsm_;
  Policy policy_;

  std::uint64_t cycles_ = 0, deadline_misses_ = 0, write_errors_ = 0;
};

}  // namespace g1

#endif  // G1_CONTROLLER_HPP
