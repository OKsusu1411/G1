#include "operator_input.hpp"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace g1 {
namespace {
constexpr double kVelocityStep = 0.1;  // m/s or rad/s per key
}

OperatorInput::OperatorInput(const PolicyConfig& policy, const std::string& velocity)
    : vx_range_(policy.vx), wz_range_(policy.wz) {
  std::stringstream fields(velocity);
  std::array<double, 3> value{};
  std::size_t count = 0;
  for (std::string field; std::getline(fields, field, ','); ++count) {
    std::size_t used = 0;
    try {
      if (count < 3) value[count] = std::stod(field, &used);
    } catch (const std::exception&) {
      used = 0;
    }
    if (count >= 3 || used == 0 || used != field.size() || !std::isfinite(value[count])) {
      throw std::runtime_error("velocity command must be three numbers VX,VY,WZ, got '" + velocity + "'");
    }
  }
  if (count != 3) throw std::runtime_error("velocity command must be three numbers VX,VY,WZ, got '" + velocity + "'");
  const auto inside = [](double v, const std::array<double, 2>& range) { return v >= range[0] && v <= range[1]; };
  if (!inside(value[0], policy.vx) || !inside(value[1], policy.vy) || !inside(value[2], policy.wz)) {
    throw std::runtime_error("velocity command '" + velocity + "' is outside the training range");
  }
  vx_ = value[0];  // vy is always 0: the policy was trained without sideways commands, and the range check enforces it
  wz_ = value[2];
}

const char* OperatorInput::help() {
  return "keys: a arm (Passive) | f FixStand | r RL | space stop (Passive) | q exit | w/s vx +/-0.1 | j/l wz +/-0.1\n"
         "remote: L2 + B stop (Passive)";
}

bool OperatorInput::handle_key(char key) {
  const std::lock_guard<std::mutex> lock(mutex_);
  switch (key) {
    case 'a': activations_.arm = true; return true;
    case 'f': activations_.fixstand = true; return true;
    case 'r': activations_.rl = true; return true;
    case ' ': stop_ = true; return true;
    case 'q': exit_ = true; return true;
    case 'w': vx_ += kVelocityStep; break;
    case 's': vx_ -= kVelocityStep; break;
    case 'j': wz_ += kVelocityStep; break;
    case 'l': wz_ -= kVelocityStep; break;
    default: return false;
  }
  vx_ = std::clamp(vx_, vx_range_[0], vx_range_[1]);
  wz_ = std::clamp(wz_, wz_range_[0], wz_range_[1]);
  char text[64];
  std::snprintf(text, sizeof text, "command vx %.2f vy 0.00 wz %.2f", vx_, wz_);
  message_ = text;
  return true;
}

Requests OperatorInput::take_requests() {
  const std::lock_guard<std::mutex> lock(mutex_);
  Requests requests = std::exchange(activations_, {});
  requests.stop = stop_.exchange(false);
  requests.exit = exit_.exchange(false);
  return requests;
}

Requests OperatorInput::take_stop() {
  const std::lock_guard<std::mutex> lock(mutex_);
  Requests requests;
  requests.stop = stop_.exchange(false);
  requests.exit = exit_.exchange(false);
  if (requests.stop || requests.exit) activations_ = {};
  return requests;
}

VelocityCommand OperatorInput::velocity() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return {static_cast<float>(vx_), 0.0F, static_cast<float>(wz_)};
}

std::string OperatorInput::take_message() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(message_, {});
}

void OperatorInput::start_keyboard() {
  if (isatty(STDIN_FILENO) != 0 && tcgetattr(STDIN_FILENO, &saved_terminal_) == 0) {
    termios single_keys = saved_terminal_;
    single_keys.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);  // Ctrl-C still raises SIGINT
    single_keys.c_cc[VMIN] = 0;
    single_keys.c_cc[VTIME] = 0;
    terminal_changed_ = tcsetattr(STDIN_FILENO, TCSAFLUSH, &single_keys) == 0;  // drops keys typed before
  }
  thread_ = std::thread([this] { read_keys(); });
}

void OperatorInput::stop_keyboard() {
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  if (terminal_changed_) tcsetattr(STDIN_FILENO, TCSANOW, &saved_terminal_);
  terminal_changed_ = false;
}

void OperatorInput::read_keys() {
  while (!quit_) {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    if (poll(&input, 1, 50) <= 0) continue;
    char key = 0;
    const ssize_t count = read(STDIN_FILENO, &key, 1);
    const bool closed = count == 0 && (!terminal_changed_ || (input.revents & POLLHUP) != 0);
    if (closed || count < 0 || (input.revents & (POLLERR | POLLNVAL)) != 0) return;
    if (count == 1) handle_key(key);
  }
}

}  // namespace g1
