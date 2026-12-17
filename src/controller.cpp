#include "controller.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <thread>
#include <utility>

namespace g1 {
namespace {

// A line that cannot be written at once is lost.
void print_line(int console, const std::string& text) {
  const std::string line = "g1_ctrl: " + text.substr(0, 1000) + "\n";
  [[maybe_unused]] const ssize_t written = write(console, line.data(), line.size());
}

}  // namespace

int open_console(bool hardware) {
  struct stat output {};
  const bool known = fstat(STDOUT_FILENO, &output) == 0;
  const bool pseudo_terminal = known && S_ISCHR(output.st_mode) && major(output.st_rdev) >= 136 && major(output.st_rdev) <= 143;
  if (pseudo_terminal || (known && S_ISFIFO(output.st_mode))) {
    const int console = open("/proc/self/fd/1", O_WRONLY | O_NONBLOCK | O_NOCTTY);
    if (console >= 0) return console;
  }
  if (hardware) throw std::runtime_error("mode hw: standard output must be a terminal window, SSH or a pipe");
  return STDOUT_FILENO;
}

Controller::Controller(const Config& config, Policy::Inference inference, OperatorInput& input)
    : config_(config), input_(input), console_(open_console(config.hardware)), fsm_(config), policy_(config, std::move(inference)) {}

void Controller::start() {
  reader_.start();
  publisher_.start();
  if (config_.hardware) motion_service_.start();
}

void Controller::run() {
  using Clock = std::chrono::steady_clock;
  const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1 / config_.control_frequency_hz));
  auto deadline = Clock::now();
  while (!fsm_.finished()) {
    deadline += period;
    run_cycle();
    const auto now = Clock::now();
    if (now > deadline) {
      ++deadline_misses_;
      deadline = now;  // go on from here: lost cycles are not made up for with a burst of commands
    } else {
      std::this_thread::sleep_until(deadline);
    }
  }
}

// One cycle. The command is computed from the state read in this very cycle. Because the policy step takes time, the
// safety conditions are read and checked a second time directly before the command leaves.
void Controller::run_cycle() {
  ++cycles_;

  // 1. Read the newest state and the requests of the operator. 2. Let the state machine decide.
  const FsmInput input = read_inputs(Read::First);
  std::uint32_t tick = input.robot.state.tick;
  fsm_.update(input);

  // 3. RL only: observation -> inference -> joint target.
  JointArray q_target{};
  std::string policy_error;
  const bool policy_step = fsm_.mode() == Mode::RL;
  if (policy_step) {
    if (fsm_.entered_rl()) policy_.reset();
    try {
      q_target = policy_.step(input.robot.state, input_.velocity()).q_target;
    } catch (const std::exception& error) {
      policy_error = error.what();
    } catch (...) {
      policy_error = "unknown exception";
    }
  }

  // 4. Check again with the newest inputs, then 5. send. Idle and Silent send nothing.
  // If this thread was held up between 4 and 5, the publisher finds that the check no longer holds: check once more.
  // The state machine then sees what has changed and chooses damping or silence.
  SendResult result = SendResult::NotValid;
  for (int attempt = 0; attempt < 2 && result == SendResult::NotValid && fsm_.publishing(); ++attempt) {
    FsmInput newest = read_inputs(Read::Second);
    newest.policy_error = policy_error;
    tick = newest.robot.state.tick;
    fsm_.recheck(newest);
    if (!fsm_.publishing()) break;
    const auto still_valid = [&] {
      const bool same_answer =
          !config_.hardware || motion_service_.last_not_released_ns() == newest.authority.last_not_released_ns;
      return same_answer && now_ns() <= fsm_.decision_expires_ns();
    };
    result = publisher_.publish(fsm_.command(newest.now_ns, q_target), newest.last_foreign_ns, still_valid);
  }
  // After ForeignCommand nothing was sent, and the next cycle goes to Silent. After Failed nothing can be done here;
  // the next cycle sends a new command.
  if (result == SendResult::Sent) fsm_.command_sent();
  if (result == SendResult::Failed) ++write_errors_;
  if (policy_step && !(result == SendResult::Sent && fsm_.mode() == Mode::RL)) ++discarded_targets_;

  // 6. Tell the operator what has changed.
  for (const auto& event : fsm_.take_events()) {
    char at[80];
    std::snprintf(at, sizeof at, " [t %.4f s, LowState tick %lld]", static_cast<double>(now_ns()) * 1e-9,
                  input.robot.received_ns != 0 ? static_cast<long long>(tick) : -1LL);
    print_line(console_, event + at);
  }
  if (const std::string text = input_.take_message(); !text.empty()) print_line(console_, text);
  if (!receiving_reported_ && input.robot.received_ns != 0) {
    receiving_reported_ = true;
    print_line(console_, "receiving LowState");
  }
}

FsmInput Controller::read_inputs(Read read) {
  FsmInput input;
  input.robot = reader_.read();
  input.last_foreign_ns = publisher_.last_foreign_ns();
  if (config_.hardware) input.authority = motion_service_.latest();
  input.requests = read == Read::First ? input_.take_requests() : input_.take_stop(input.robot.stop_chord);
  input.now_ns = now_ns();  // last: waiting for any of the above counts as age
  return input;
}

std::string Controller::report() {
  const MessageCounters counters = reader_.read().counters;
  return "cycles " + std::to_string(cycles_) + ", deadline misses " + std::to_string(deadline_misses_) +
         ", policy targets not sent " + std::to_string(discarded_targets_) + "\nLowState accepted " +
         std::to_string(counters.accepted) + ", rejected " + std::to_string(counters.rejected_total()) +
         ", write errors " + std::to_string(write_errors_) + "\n";
}

}  // namespace g1
