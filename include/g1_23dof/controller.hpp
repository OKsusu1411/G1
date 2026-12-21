// The control loop: one thread, 100 cycles per second, everything in order. See run_cycle() in controller.cpp.
#ifndef G1_CONTROLLER_HPP
#define G1_CONTROLLER_HPP

#include <atomic>
#include <cstdint>
#include <istream>
#include <string>

#include "g1_23dof/authority.hpp"
#include "g1_23dof/config.hpp"
#include "g1_23dof/fsm.hpp"
#include "g1_23dof/gamepad.hpp"
#include "g1_23dof/io.hpp"
#include "g1_23dof/policy.hpp"

namespace g1 {

inline constexpr unsigned kFirstPseudoTerminal = 136, kLastPseudoTerminal = 143;  // Linux device numbers of /dev/pts/*

// Descriptor for the messages of the control loop. A pseudo terminal (window, SSH, tmux) or a pipe is opened a second
// time without blocking, so that a write never waits. (O_NONBLOCK on standard output itself would also change it for
// the shell.) Anything else can wait for a disk or the kernel's console: simulation uses it as it is, hardware mode
// refuses to start.
int open_console(bool hardware);

// Hardware mode starts only after a person has typed HARDWARE at a terminal.
bool operator_confirms_hardware(std::istream& input, bool input_is_terminal);

// Must never be destroyed once start() was called: callbacks of the SDK use it. End the program with finish_process().
class Controller {
 public:
  Controller(const Config& config, Policy::Inference inference);

  // Opens the topics, listens for 2 s and checks whether this program may begin to send. Throws if not. The network
  // must be open. In hardware mode the robot's motion service is released after the other start checks and before
  // the final ones (authority.hpp). Nothing is sent here:
  // run() sends the first command, and is called only if start() has returned.
  void start();
  void run();  // the control loop; returns when the program should end
  void request_exit() { exit_requested_ = true; }  // for signal handlers: only sets an atomic flag
  bool lost_authority() const { return fsm_.lost_authority(); }
  // After run(), when nothing is sent any more: gives control back to the robot's motion service, in hardware mode at
  // a normal end only (not after a loss of authority, not in simulation, not if no mode was active at the start).
  // Returns what happened; throws if the return failed (authority.hpp).
  std::string return_control();
  std::string report() const;  // counters as text

 private:
  void run_cycle();
  // Adds the other inputs and the time to what was read from the robot.
  FsmInput set_fsm(const StateSnapshot& robot) const;
  JointArray run_policy(const StateSnapshot& robot);
  void print_messages();

  const Config config_;
  const int console_;  // file descriptor for messages; never blocks

  StateReader reader_;
  CommandPublisher publisher_;
  MotionServiceMonitor motion_service_;  // hardware only
  std::string released_mode_;            // hardware: the motion mode released at the start; empty = none was active
  Fsm fsm_;
  Policy policy_;

  std::atomic<bool> exit_requested_{false};
  Gamepad previous_gamepad_;  // of the last cycle: an activation counts only when its button goes down

  std::uint64_t cycles_ = 0, deadline_misses_ = 0, write_errors_ = 0;
};

}  // namespace g1

#endif  // G1_CONTROLLER_HPP
