#include "controller.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#include <chrono>
#include <exception>
#include <stdexcept>
#include <thread>
#include <utility>

namespace g1 {

int open_console(bool hardware) {
  struct stat output {};
  fstat(STDOUT_FILENO, &output);
  constexpr unsigned kFirstPseudoTerminal = 136, kLastPseudoTerminal = 143;  // Linux device numbers of /dev/pts/*
  const unsigned device = major(output.st_rdev);
  const bool pseudo_terminal =
      S_ISCHR(output.st_mode) && device >= kFirstPseudoTerminal && device <= kLastPseudoTerminal;
  if (pseudo_terminal || S_ISFIFO(output.st_mode)) {
    const int console = open("/proc/self/fd/1", O_WRONLY | O_NONBLOCK | O_NOCTTY);
    if (console >= 0) return console;
  }
  if (hardware) throw std::runtime_error("mode hw: standard output must be a terminal window, SSH or a pipe");
  return STDOUT_FILENO;
}

Controller::Controller(const Config& config, Policy::Inference inference, OperatorInput& input)
    : config_(config),
      input_(input),
      console_(open_console(config.hardware)),
      fsm_(config),
      policy_(config, std::move(inference)) {}

void Controller::start() {
  reader_.start();
  publisher_.start();
  if (config_.hardware) motion_service_.start();
}

void Controller::run() {
  using Clock = std::chrono::steady_clock;
  const std::chrono::duration<double> period_s(1 / config_.control_frequency_hz);
  const auto period = std::chrono::duration_cast<Clock::duration>(period_s);
  auto deadline = Clock::now();
  while (!fsm_.finished()) {
    deadline += period;
    run_cycle();
    ++cycles_;

    // 6. Wait for the next cycle.
    const auto now = Clock::now();
    if (now > deadline) {
      ++deadline_misses_;
      deadline = now;  // go on from here: lost cycles are not made up for with a burst of commands
    } else {
      std::this_thread::sleep_until(deadline);
    }
  }
}

// One cycle. The command is computed from the state read in this very cycle: no buffer between policy and robot.
void Controller::run_cycle() {
  // 1. Read robot state and operator input.
  FsmInput input = read_inputs();
  input.requests = input_.take_requests();

  // 2. Update the state machine: faults first, then the operator's requests.
  fsm_.update(input);

  // 3. Run the policy if it is in control. Outside RL its memory is kept empty, as at the start of a training episode.
  PolicyResult policy;
  if (fsm_.mode() == Mode::RL) {
    policy = run_policy(input.robot.state);
  } else {
    policy_.reset();
  }

  // 4. + 5. Check again, generate the motor command and publish it. Idle and Silent send nothing.
  if (fsm_.publishing()) check_and_send(policy);

  print_messages();
}

FsmInput Controller::read_inputs() {
  FsmInput input;
  input.robot = reader_.read();
  input.last_foreign_ns = publisher_.last_foreign_ns();
  if (config_.hardware) input.authority = motion_service_.latest();
  input.now_ns = now_ns();  // last: waiting for any of the above counts as age
  return input;
}

Controller::PolicyResult Controller::run_policy(const RobotState& state) {
  PolicyResult result;
  try {
    result.q_target = policy_.step(state, input_.velocity());
  } catch (const std::exception& error) {  // must not end the program: the state machine answers with damping
    result.error = error.what();
  }
  return result;
}

// The inference takes time, so the world can have changed since the first check: look again directly before sending.
void Controller::check_and_send(const PolicyResult& policy) {
  // Normally one pass. If the thread was held up between check and write, the publisher refuses the outdated command;
  // the second pass then lets the state machine see what has changed, so that damping is sent instead.
  for (int pass = 0; pass < 2; ++pass) {
    FsmInput newest = read_inputs();
    newest.requests = input_.take_stop(newest.robot.stop_chord);
    newest.policy_error = policy.error;
    fsm_.recheck(newest);
    if (!fsm_.publishing()) return;

    const auto still_valid = [&] {
      const bool same_answer =
          !config_.hardware || motion_service_.last_not_released_ns() == newest.authority.last_not_released_ns;
      return same_answer && now_ns() <= fsm_.decision_expires_ns();
    };
    const JointCommand command = fsm_.command(newest.now_ns, policy.q_target);
    const SendResult result = publisher_.publish(command, newest.last_foreign_ns, still_valid);
    if (result == SendResult::Sent) fsm_.command_sent();
    if (result == SendResult::Failed) ++write_errors_;  // the next cycle sends a new command
    if (result != SendResult::NotValid) return;         // a foreign command is seen by the next cycle: Silent
  }
}

void Controller::print_messages() {
  auto messages = fsm_.take_events();
  if (const std::string text = input_.take_message(); !text.empty()) messages.push_back(text);
  for (const auto& message : messages) {
    const std::string line = "g1_ctrl: " + message + "\n";
    [[maybe_unused]] const ssize_t written = write(console_, line.data(), line.size());  // lost if nobody reads
  }
}

std::string Controller::report() const {
  return "cycles " + std::to_string(cycles_) + ", deadline misses " + std::to_string(deadline_misses_) +
         ", write errors " + std::to_string(write_errors_) + "\n";
}

}  // namespace g1
