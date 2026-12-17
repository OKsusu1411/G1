#include "controller.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <thread>
#include <utility>
#include <vector>

namespace g1 {
namespace {

std::vector<std::string> joint_names(const Config& config) {
  std::vector<std::string> names;
  for (const auto& joint : config.joints) names.push_back(joint.name);
  return names;
}

}  // namespace

Controller::Controller(const Config& config, const ControllerOptions& options, Policy::Inference inference,
                       OperatorInput& input)
    : config_(config),
      hardware_(options.hardware),
      input_(input),
      fsm_(config, options.hardware, options.arm_into_rl),
      policy_(config, std::move(inference)),
      log_(joint_names(config), options.log_file) {}

void Controller::start() {
  log_.start();
  reader_.start();
  publisher_.start();
  if (hardware_) motion_service_.start();
}

void Controller::run() {
  using Clock = std::chrono::steady_clock;
  const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(config_.control.period_s));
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
  log_.stop();
}

// One cycle. The command is computed from the state read in this very cycle. Because the policy step takes time, the
// safety conditions are read and checked a second time directly before the command leaves.
void Controller::run_cycle() {
  CycleRecord record;
  record.cycle = cycles_++;
  record.start_ns = now_ns();

  // 1. Read the newest state and the requests of the operator. 2. Let the state machine decide.
  const FsmInput input = read_inputs(Read::First);
  std::uint32_t tick = input.robot.state.tick;
  fsm_.update(input);

  // 3. RL only: observation -> inference -> joint target.
  PolicyOutput policy_output;
  std::string policy_error;
  const bool policy_step = fsm_.mode() == Mode::RL;
  if (policy_step) {
    if (fsm_.entered_rl()) policy_.reset();
    record.velocity = input_.velocity();
    try {
      policy_output = policy_.step(input.robot.state, record.velocity);
      observation_.add(policy_output.observation_ns);
      inference_.add(policy_output.inference_ns);
      policy_step_.add(policy_output.observation_ns + policy_output.inference_ns);
    } catch (const std::exception& error) {
      policy_error = error.what();
    } catch (...) {
      policy_error = "unknown exception";
    }
  }

  // 4. Check again with the newest inputs, then 5. send. Idle and Silent send nothing.
  // If this thread was held up between 4 and 5, the publisher finds that the check has expired: check once more. The
  // state machine then sees what is too old and chooses damping or silence.
  const std::int64_t send_start_ns = now_ns();
  const std::int64_t previous_write_ns = publisher_.last_write_ns();
  SendResult result = SendResult::Expired;
  std::int64_t authority_ns = 0;
  for (int attempt = 0; attempt < 2 && result == SendResult::Expired && fsm_.publishing(); ++attempt) {
    FsmInput newest = read_inputs(Read::Second);
    newest.policy_error = policy_error;
    tick = newest.robot.state.tick;
    authority_ns = newest.authority.checked_ns;
    fsm_.recheck(newest);
    if (!fsm_.publishing()) break;
    const bool denied = hardware_ && motion_service_.latest().last_not_released_ns != newest.authority.last_not_released_ns;
    if (!denied) {  // else: the motion service has answered differently since the read
      result = publisher_.publish(fsm_.command(newest.now_ns, policy_output.q_target), newest.last_foreign_ns,
                                  fsm_.decision_expires_ns());
    }
  }
  // After ForeignCommand nothing was sent, and the next cycle goes to Silent. After Failed nothing can be done here;
  // the next cycle sends a new command.
  if (result == SendResult::Sent) fsm_.command_sent();
  if (result == SendResult::Failed) ++write_errors_;
  const bool target_sent = result == SendResult::Sent && fsm_.mode() == Mode::RL;
  if (const std::int64_t write_ns = publisher_.last_write_ns(); write_ns != previous_write_ns) {
    if (previous_write_ns != 0) {
      const std::int64_t interval = write_ns - previous_write_ns;
      command_interval_.add(interval);
      jitter_.add(std::llabs(interval - static_cast<std::int64_t>(config_.control.period_s * 1e9)));
    }
    record.state_age_ns = write_ns - input.robot.received_ns;
    state_age_.add(record.state_age_ns);
    if (hardware_) authority_age_.add(write_ns - authority_ns);
    send_.add(now_ns() - send_start_ns);
  }
  if (policy_step && !target_sent) ++discarded_targets_;

  // 6. Hand everything to the log thread.
  for (const auto& event : fsm_.take_events()) {
    char at[80];
    std::snprintf(at, sizeof at, " [t %.4f s, LowState tick %lld]", static_cast<double>(now_ns()) * 1e-9,
                  input.robot.received_ns != 0 ? static_cast<long long>(tick) : -1LL);
    log_.message(event + at);
  }
  if (const std::string text = input_.take_message(); !text.empty()) log_.message(text);
  if (!receiving_reported_ && input.robot.received_ns != 0) {
    receiving_reported_ = true;
    log_.message("receiving LowState");
  }
  record.mode = fsm_.mode();
  record.sent = result == SendResult::Sent;
  record.policy_step = policy_step && policy_error.empty();
  record.rl_entry = fsm_.rl_entries();
  record.state = input.robot.state;
  record.torso = input.robot.torso;
  record.q_target = policy_output.q_target;
  record.action = policy_output.action;
  record.observation_ns = policy_output.observation_ns;
  record.inference_ns = policy_output.inference_ns;
  record.send_ns = now_ns() - send_start_ns;
  record.cycle_ns = now_ns() - record.start_ns;
  cycle_.add(record.cycle_ns);
  log_.add(record);
}

FsmInput Controller::read_inputs(Read read) {
  FsmInput input;
  input.robot = reader_.read();
  input.last_foreign_ns = publisher_.last_foreign_ns();
  if (hardware_) input.authority = motion_service_.latest();
  input.requests = read == Read::First ? input_.take_requests() : input_.take_stop(input.robot.stop_chord);
  input.now_ns = now_ns();  // last: waiting for any of the above counts as age
  return input;
}

std::string Controller::report() {
  const MessageCounters counters = reader_.read().counters;
  std::string text;
  const auto line = [&](const char* name, const DurationStats& stats, const char* note) {
    char label[24];
    std::snprintf(label, sizeof label, "%-18s", name);
    text += label + stats.text() + note + "\n";
  };
  line("control period", command_interval_, " (time between two writes)");
  line("jitter", jitter_, " (difference of the control period from 10 ms)");
  line("cycle", cycle_, " (work in one cycle)");
  line("observation", observation_, "");
  line("inference", inference_, "");
  line("policy step", policy_step_, " (observation and inference)");
  line("send", send_, " (second check, command, write)");
  line("LowState age", state_age_, " (state of this cycle, at the write)");
  if (hardware_) line("authority age", authority_age_, " (answer of the motion service, at the write)");
  text += "cycles " + std::to_string(cycles_) + ", deadline misses " + std::to_string(deadline_misses_) +
          ", policy targets not sent " + std::to_string(discarded_targets_) + ", log records lost " +
          std::to_string(log_.dropped()) + "\n";
  text += "LowState accepted " + std::to_string(counters.accepted) + ", rejected " +
          std::to_string(counters.rejected_total()) + ", write errors " + std::to_string(write_errors_) + "\n";
  return text;
}

}  // namespace g1
