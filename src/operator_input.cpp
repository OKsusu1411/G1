#include "operator_input.hpp"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <thread>
#include <utility>

namespace g1 {

constexpr double kVelocityStep = 0.1;  // m/s or rad/s per key

bool operator_confirms_hardware(std::istream& input, bool input_is_terminal) {
  std::string line;
  return input_is_terminal && std::getline(input, line) && line == "HARDWARE";
}

void OperatorInput::start_keyboard() {
  if (isatty(STDIN_FILENO) != 0 && tcgetattr(STDIN_FILENO, &saved_terminal_) == 0) {
    termios single_keys = saved_terminal_;
    single_keys.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);  // Ctrl-C still raises SIGINT
    single_keys.c_cc[VMIN] = 1;
    single_keys.c_cc[VTIME] = 0;
    terminal_changed_ = tcsetattr(STDIN_FILENO, TCSAFLUSH, &single_keys) == 0;  // drops keys typed before
  }
  std::thread([this] {
    char key = 0;
    while (true) {
      pollfd terminal{STDIN_FILENO, POLLIN, 0};  // waits also if another program has made the terminal non-blocking
      poll(&terminal, 1, -1);
      const ssize_t count = read(STDIN_FILENO, &key, 1);
      if (count == 1) handle_key(key);
      if (count == 0 || (count < 0 && errno != EAGAIN && errno != EINTR)) return;  // closed
    }
  }).detach();
}

void OperatorInput::restore_terminal() {
  if (terminal_changed_) tcsetattr(STDIN_FILENO, TCSANOW, &saved_terminal_);
}

void OperatorInput::handle_key(char key) {
  const std::lock_guard<std::mutex> lock(mutex_);
  switch (key) {
    case 'f': pending_.fixstand = true; return;
    case 'r': pending_.rl = true; return;
    case ' ': pending_.stop = true; return;
    case 'q': exit_ = true; return;
    case 'w': vx_ += kVelocityStep; break;
    case 's': vx_ -= kVelocityStep; break;
    case 'a': wz_ += kVelocityStep; break;
    case 'd': wz_ -= kVelocityStep; break;
    default: return;
  }
  vx_ = std::clamp(vx_, config_.vx_range[0], config_.vx_range[1]);  // the policy knows only the range of its training
  wz_ = std::clamp(wz_, config_.wz_range[0], config_.wz_range[1]);
  char text[64];
  std::snprintf(text, sizeof text, "command vx %.2f wz %.2f", vx_, wz_);
  message_ = text;
}

Requests OperatorInput::take_requests() {
  const std::lock_guard<std::mutex> lock(mutex_);
  Requests requests = std::exchange(pending_, {});
  requests.exit = exit_.exchange(false);
  return requests;
}

Requests OperatorInput::peek_requests() {
  const std::lock_guard<std::mutex> lock(mutex_);
  Requests requests = pending_;
  requests.exit = exit_;
  return requests;
}

VelocityCommand OperatorInput::velocity() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return {static_cast<float>(vx_), 0, static_cast<float>(wz_)};
}

std::string OperatorInput::take_message() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(message_, {});
}

}  // namespace g1
