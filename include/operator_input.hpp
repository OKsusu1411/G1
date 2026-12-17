// What the operator wants: single keys on the terminal. (The stop chord of the wireless remote is read in io.cpp.)
#ifndef G1_OPERATOR_INPUT_HPP
#define G1_OPERATOR_INPUT_HPP

#include <termios.h>

#include <atomic>
#include <istream>
#include <mutex>
#include <string>

#include "config.hpp"
#include "types.hpp"

namespace g1 {

inline constexpr const char* kKeyHelp =
    "keys: a arm (Passive) | f FixStand | r RL | space stop (Passive) | q exit | w/s vx +/-0.1 | j/l wz +/-0.1\n"
    "remote: L2 + B stop (Passive)";

struct Requests {
  bool arm = false, fixstand = false, rl = false;  // activations
  bool stop = false, exit = false;                 // always win over activations
};

// Hardware mode starts only after a person has typed HARDWARE at a terminal.
bool operator_confirms_hardware(std::istream& input, bool input_is_terminal);

// Keys are collected by a thread and taken by the control loop. Must never be destroyed after start_keyboard().
class OperatorInput {
 public:
  explicit OperatorInput(const Config& config) : config_(config) {}

  void start_keyboard();    // single keys without echo. If stdin is closed, the last command stays
  void restore_terminal();  // before the program ends
  void handle_key(char key);
  void request_exit() { exit_ = true; }  // for signal handlers: only sets an atomic flag

  Requests take_requests();  // everything since the last call
  // For the second check of a cycle: only stop and exit. A stop, also the one of the remote, deletes the activations
  // that still wait, so that a key pressed before a stop cannot act after it.
  Requests take_stop(bool remote_stop);

  VelocityCommand velocity();
  std::string take_message();  // text for the operator after a velocity key

 private:
  const Config config_;
  std::atomic<bool> exit_{false};  // not protected by the mutex: a signal handler must not lock

  std::mutex mutex_;  // protects the next four
  Requests pending_;
  double vx_ = 0, wz_ = 0;  // start with zero velocity; vy is always 0
  std::string message_;

  bool terminal_changed_ = false;
  termios saved_terminal_{};
};

}  // namespace g1

#endif  // G1_OPERATOR_INPUT_HPP
