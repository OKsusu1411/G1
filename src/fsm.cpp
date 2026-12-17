#include "fsm.hpp"

#include <algorithm>
#include <utility>

namespace g1 {

// Reviewed safety values: a change needs its own evidence and review. See also kStateTimeoutNs (io.hpp),
// kAuthorityMaxAgeNs (authority.hpp) and kPassiveKd (joint_command.cpp).
constexpr std::int64_t kMs = 1'000'000;  // [ns]
constexpr double kMaxTiltRad = 1;                           // FixStand and RL: more than this from upright is a fault
constexpr int kMaxRejectStreak = 3;                         // this many invalid LowStates in a row are a fault
constexpr std::int64_t kFixStandDurationNs = 3000 * kMs;    // time to the default pose; RL is possible afterwards
constexpr std::int64_t kExitDampingNs = 2000 * kMs;         // damping before the program ends
constexpr std::int64_t kCommandTimeoutNs = 30 * kMs;        // an RL command is not sent if its robot state is older
constexpr std::int64_t kFirstCommandTimeoutNs = 20 * kMs;   // the first RL command must be sent this soon after RL entry
constexpr std::int64_t kForeignQuietNs = 500 * kMs;         // arming: no foreign LowCmd for this long

const char* to_string(Mode mode) {
  switch (mode) {
    case Mode::Idle: return "IDLE";
    case Mode::Passive: return "Passive";
    case Mode::FixStand: return "FixStand";
    case Mode::RL: return "RL";
    case Mode::Silent: return "SILENT";
  }
  return "?";
}

// ------------------------------------------------------------------------------------------------- the two decisions

void Fsm::update(const FsmInput& input) {
  armed_now_ = false;
  command_state_ns_ = input.robot.received_ns;

  if (mode_ == Mode::Idle) {  // nothing is being sent, so there is nothing to protect yet
    if (input.requests.exit) {
      events_.push_back("exit from IDLE");
      finished_ = true;
    } else if (!input.requests.stop) {
      operator_requests(input);
    }
    return;
  }
  const Fault fault = first_fault(input);
  if (fault.reaction == Reaction::None) {
    operator_requests(input);  // only a healthy cycle may activate something
  } else {
    react(fault, input.now_ns);
  }
}

void Fsm::recheck(const FsmInput& input) {
  const Fault fault = first_fault(input);
  const bool healthy = fault.reaction == Reaction::None;
  if (!healthy && armed_now_) {  // nothing has been sent yet: as if arm had never been pressed
    mode_ = Mode::Idle;
    events_.clear();
    refuse("arm: " + fault.reason);
    finished_ = input.requests.exit;
    return;
  }
  if (!healthy) react(fault, input.now_ns);

  // The thread can still be held up between this decision and the write. So the decision ends when the first of the
  // things it relies on is over its limit. The age of the robot state does not matter for the damping after a fault.
  std::int64_t expires = kNeverExpires;
  if (healthy) expires = input.robot.received_ns + kStateTimeoutNs;
  if (mode_ == Mode::RL) expires = std::min(expires, target_expires_ns());
  if (exiting_) expires = std::min(expires, exit_start_ns_ + kExitDampingNs);
  if (config_.hardware) expires = std::min(expires, input.authority.checked_ns + kAuthorityMaxAgeNs);
  decision_expires_ns_ = expires;
}

// ------------------------------------------------------------------------------------------------------------ faults

// The order is the priority. It follows from what is still allowed: without authority not even damping may be sent,
// and an exit must not be held up by anything else. All later faults lead to damping, so their order only decides
// which reason is reported.
Fsm::Fault Fsm::first_fault(const FsmInput& input) const {
  // 1. Another program commands the motors. Compared with the time at arming, not by age: one message is enough.
  if (input.last_foreign_ns != foreign_at_arming_ns_) return {Reaction::Silence, "another LowCmd publisher"};
  if (!motion_service_released(input) || input.authority.last_not_released_ns != not_released_at_arming_ns_) {
    return {Reaction::Silence, "motion service not confirmed released"};
  }

  // 2. Exit. Once begun, the damping goes on whatever the robot state is.
  if (input.requests.exit || exiting_) return {Reaction::Exit, "exit"};

  // 3. The robot state cannot be trusted.
  const std::string problem = state_problem(input);
  if (!problem.empty()) return {Reaction::Damp, "LowState: " + problem};

  // 4. The policy failed, or its target comes from a robot state that is too old.
  if (mode_ == Mode::RL) {
    if (!input.policy_error.empty()) return {Reaction::Damp, "policy error: " + input.policy_error};
    if (input.now_ns > target_expires_ns()) {
      return {Reaction::Damp, first_command_pending_ ? "first policy target too late" : "stale policy target"};
    }
  }

  // 5. The robot is falling. Passive stays possible in any orientation.
  const bool active = mode_ == Mode::FixStand || mode_ == Mode::RL;
  if (active && tilt(input.robot.state.quaternion) > kMaxTiltRad) return {Reaction::Damp, "bad orientation"};

  // 6. The operator's stop.
  if (input.requests.stop || input.robot.stop_chord) return {Reaction::Damp, "user stop"};
  return {};
}

void Fsm::react(const Fault& fault, std::int64_t now_ns) {
  switch (fault.reaction) {
    case Reaction::None:
      break;
    case Reaction::Damp:
      go(Mode::Passive, fault.reason);  // no effect, and no event, if it is Passive already
      break;
    case Reaction::Silence:  // two programs that command the same motors are worse than none
      go(Mode::Silent, "authority lost; publishing stopped (" + fault.reason + ")");
      lost_authority_ = true;
      finished_ = true;
      break;
    case Reaction::Exit:
      if (!exiting_) {
        exiting_ = true;
        exit_start_ns_ = now_ns;
        events_.push_back("exit requested: damping, then stop");
        go(Mode::Passive, "exit");
      } else if (now_ns - exit_start_ns_ >= kExitDampingNs) {
        events_.push_back("exit sequence complete; publishing stopped");
        mode_ = Mode::Silent;
        finished_ = true;
      }
      break;
  }
}

std::string Fsm::state_problem(const FsmInput& input) const {
  const StateSnapshot& robot = input.robot;
  if (robot.wrong_mode) return "wrong mode_machine or mode_pr";
  if (robot.reject_streak >= kMaxRejectStreak) return std::string("invalid messages, ") + to_string(robot.last_reject);
  // Before the first message received_ns is 0, which is too old as well. The gap finds an interruption that was already
  // over when this cycle looked.
  const std::int64_t longest_silence = std::max(input.now_ns - robot.received_ns, robot.longest_gap_ns);
  if (longest_silence > kStateTimeoutNs) return "no valid message for 20 ms";
  return "";
}

bool Fsm::motion_service_released(const FsmInput& input) const {
  if (!config_.hardware) return true;
  return input.authority.released() && input.now_ns - input.authority.checked_ns <= kAuthorityMaxAgeNs;
}

std::int64_t Fsm::target_expires_ns() const {
  const std::int64_t expires = command_state_ns_ + kCommandTimeoutNs;
  return first_command_pending_ ? std::min(expires, mode_start_ns_ + kFirstCommandTimeoutNs) : expires;
}

// ------------------------------------------------------------------------------------------------ operator's requests

void Fsm::operator_requests(const FsmInput& input) {
  const Requests& requests = input.requests;
  switch (mode_) {
    case Mode::Idle:
      if (requests.arm) {
        try_to_arm(input);
      } else if (requests.fixstand || requests.rl) {
        refuse("arm first");
      }
      break;

    case Mode::Passive:
      if (requests.fixstand) {
        if (tilt(input.robot.state.quaternion) > kMaxTiltRad) return refuse("FixStand: bad orientation");
        fixstand_start_q_ = input.robot.state.q;  // start where the joints are, so that the command does not jump
        mode_start_ns_ = input.now_ns;
        go(Mode::FixStand, "user");
      } else if (requests.rl) {
        refuse("RL: only from a finished FixStand");
      }
      break;

    case Mode::FixStand:
      if (requests.rl) {
        if (input.now_ns - mode_start_ns_ < kFixStandDurationNs) return refuse("RL: FixStand not finished");
        mode_start_ns_ = input.now_ns;
        first_command_pending_ = true;
        go(Mode::RL, "user");
      }
      break;

    case Mode::RL:
    case Mode::Silent:
      break;
  }
}

// Arming = the first moment at which this program may send. The times of the last foreign command and of the last
// answer "not released" are remembered: any later one is a loss of authority.
void Fsm::try_to_arm(const FsmInput& input) {
  const std::string problem = state_problem(input);
  if (!problem.empty()) return refuse("arm: LowState: " + problem);
  if (input.robot.stop_chord) return refuse("arm: stop is pressed on the remote");
  if (!motion_service_released(input)) return refuse("arm: motion service not confirmed released");
  if (input.last_foreign_ns != 0 && input.now_ns - input.last_foreign_ns < kForeignQuietNs) {
    return refuse("arm: another LowCmd publisher");
  }
  foreign_at_arming_ns_ = input.last_foreign_ns;
  not_released_at_arming_ns_ = input.authority.last_not_released_ns;
  armed_now_ = true;
  go(Mode::Passive, "armed");
}

void Fsm::go(Mode mode, const std::string& reason) {
  if (mode == mode_) return;
  events_.push_back(std::string(to_string(mode_)) + " -> " + to_string(mode) + ": " + reason);
  mode_ = mode;
}

std::vector<std::string> Fsm::take_events() { return std::exchange(events_, {}); }

// ----------------------------------------------------------------------------------------------------------- command

JointCommand Fsm::command(std::int64_t now_ns, const JointArray& q_target) const {
  if (mode_ == Mode::RL) return make_policy_command(config_, q_target);
  if (mode_ == Mode::FixStand) {
    const double progress = static_cast<double>(now_ns - mode_start_ns_) / static_cast<double>(kFixStandDurationNs);
    return make_fixstand_command(config_, fixstand_start_q_, progress);
  }
  return make_passive_command();
}

}  // namespace g1
