// What the operator wants: single keys on the terminal. (The stop chord of the wireless remote is read in io.cpp.)
#ifndef G1_OPERATOR_INPUT_HPP
#define G1_OPERATOR_INPUT_HPP

#include <termios.h>

#include <array>
#include <atomic>
#include <istream>
#include <mutex>
#include <string>
#include <thread>

#include "config.hpp"
#include "types.hpp"

namespace g1 {

struct Requests {
  bool arm = false, fixstand = false, rl = false;  // activations
  bool stop = false, exit = false;                 // always win over activations
};

// Hardware mode starts only after a person has typed HARDWARE at a terminal.
bool operator_confirms_hardware(std::istream& input, bool input_is_terminal);

class OperatorInput {
 public:
  explicit OperatorInput(const Config& config) : vx_range_(config.vx_range), wz_range_(config.wz_range) {}
  ~OperatorInput() { stop_keyboard(); }

  // Reads keys from stdin in its own thread. A terminal is switched to single keys without echo, and back by
  // stop_keyboard(). If stdin is closed, the controller keeps running with the last command.
  void start_keyboard();
  void stop_keyboard();

  static const char* help();
  // Applies one key; returns false for a key without meaning.
  bool handle_key(char key);

  // For signal handlers: only sets an atomic flag.
  void request_exit() { exit_ = true; }

  // Both are called by the control loop. take_requests() returns everything since the last call. take_stop() returns
  // only stop and exit; if one of them is set, or `remote_stop`, activations that still wait are deleted.
  Requests take_requests();
  Requests take_stop(bool remote_stop);

  VelocityCommand velocity() const;
  std::string take_message();  // text for the operator after a velocity key

 private:
  void read_keys();

  std::atomic<bool> stop_{false}, exit_{false};
  static_assert(std::atomic<bool>::is_always_lock_free, "needed in signal handlers");

  mutable std::mutex mutex_;  // protects the next four
  Requests activations_;
  double vx_ = 0, wz_ = 0;  // start with zero velocity; vy is always 0
  std::string message_;

  const std::array<double, 2> vx_range_, wz_range_;
  std::atomic<bool> quit_{false};
  std::thread thread_;
  bool terminal_changed_ = false;
  termios saved_terminal_{};
};

}  // namespace g1

#endif  // G1_OPERATOR_INPUT_HPP
