#include "fsm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <utility>

namespace g1 {
namespace {

// Reviewed safety values: a change needs its own evidence and review. See also kStateTimeoutNs in io.hpp.
constexpr double kMaxTiltRad = 1;               // FixStand and RL: more than this from upright is a fault
constexpr double kFixStandDurationS = 3;        // time to reach the default pose; RL is possible afterwards
constexpr double kExitDampingS = 2;             // damping before the program ends
constexpr double kCommandTimeoutS = 0.03;       // an RL command is not sent if the state behind it is older
constexpr double kFirstCommandTimeoutS = 0.02;  // the first RL command must be sent this soon after RL entry
constexpr std::int64_t kForeignQuietNs = 500'000'000;       // arming: no foreign LowCmd for this long
constexpr std::int64_t kAuthorityMaxAgeNs = 1'000'000'000;  // the answer of the motion service must be this fresh
constexpr int kMaxRejectStreak = 3;                         // this many invalid LowStates in a row are a fault

std::int64_t to_ns(double seconds) { return static_cast<std::int64_t>(std::llround(seconds * 1e9)); }

std::string milliseconds(std::int64_t ns) {
  char text[32];
  std::snprintf(text, sizeof text, "%.1f ms", static_cast<double>(ns) * 1e-6);
  return text;
}

}  // namespace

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

Fsm::Fsm(const Config& config, bool hardware, bool arm_into_rl)
    : config_(config), hardware_(hardware), arm_into_rl_(arm_into_rl) {
  if (hardware_ && arm_into_rl_) throw std::runtime_error("arming directly into RL is possible in simulation only");
}

// ------------------------------------------------------------------------------------------------- the two decisions

void Fsm::update(const FsmInput& input) {
  armed_now_ = false;
  entered_rl_ = false;
  command_state_ns_ = input.robot.received_ns;

  if (mode_ == Mode::Idle) {
    if (input.requests.exit) {
      events_.push_back("exit from IDLE");
      finished_ = true;
    } else if (!input.requests.stop) {
      operator_requests(input);
    }
    return;
  }
  const Finding finding = first_fault(input);
  if (finding.fault != Fault::None) {
    react(finding, input.now_ns);
  } else {
    operator_requests(input);
  }
}

void Fsm::recheck(const FsmInput& input) {
  const Finding finding = first_fault(input);
  if (finding.fault != Fault::None && armed_now_) {  // nothing has been sent yet: as if arm had never been pressed
    mode_ = Mode::Idle;
    rl_entries_ = 0;
    events_.clear();
    refuse("arm: " + finding.reason);
    finished_ = input.requests.exit;
    return;
  }
  if (finding.fault != Fault::None) react(finding, input.now_ns);

  // The first moment at which something that was just accepted is over its limit.
  decision_expires_ns_ = kNeverExpires;
  const auto until = [this](std::int64_t time_ns) { decision_expires_ns_ = std::min(decision_expires_ns_, time_ns); };
  if (hardware_) until(input.authority.checked_ns + kAuthorityMaxAgeNs);
  if (exiting_) until(exit_start_ns_ + to_ns(kExitDampingS));
  if (finding.fault == Fault::None) until(input.robot.received_ns + kStateTimeoutNs);
  if (mode_ == Mode::RL) until(target_expires_ns());
  // After a fault only damping is possible, and for that the age of the robot state does not matter.
}

// ------------------------------------------------------------------------------------------------------------ faults

Fsm::Finding Fsm::first_fault(const FsmInput& input) const {
  // 1. Another program commands the motors, or the motion service is active or silent. Times of reception are
  //    compared, not ages: a foreign command counts however late this cycle runs.
  if (input.last_foreign_ns != foreign_at_arming_ns_) return {Fault::AuthorityLost, "another LowCmd publisher"};
  if (!motion_service_released(input) || input.authority.last_not_released_ns != not_released_at_arming_ns_) {
    return {Fault::AuthorityLost, "motion service not confirmed released"};
  }

  // 2. Exit. Once begun, the damping goes on whatever the robot state is.
  if (input.requests.exit || exiting_) return {Fault::Exit, "exit"};

  // 3. The robot state cannot be trusted.
  const std::string problem = state_problem(input);
  if (!problem.empty()) return {Fault::BadState, "invalid or stale LowState (" + problem + ")"};

  // 4. The policy failed or its result is too old to be sent.
  if (mode_ == Mode::RL) {
    if (!input.policy_error.empty()) return {Fault::PolicyError, "policy error: " + input.policy_error};
    if (input.now_ns > target_expires_ns()) {
      return {Fault::PolicyError, first_command_pending_ ? "first policy target too late" : "stale policy target"};
    }
  }

  // 5. The robot is falling. Passive stays possible in any orientation.
  const bool active = mode_ == Mode::FixStand || mode_ == Mode::RL;
  if (active && tilt(input.robot.state.quaternion) > kMaxTiltRad) {
    return {Fault::Tilted, "bad orientation"};
  }

  // 6. The operator's stop.
  if (input.requests.stop || input.robot.stop_chord) return {Fault::Stop, "user stop"};
  return {};
}

void Fsm::react(const Finding& finding, std::int64_t now_ns) {
  if (finding.fault == Fault::AuthorityLost) {
    go(Mode::Silent, "authority lost; publishing stopped (" + finding.reason + ")");
    lost_authority_ = true;
    finished_ = true;
    return;
  }
  if (finding.fault == Fault::Exit) {
    if (!exiting_) {
      exiting_ = true;
      exit_start_ns_ = now_ns;
      events_.push_back("exit requested: damping, then stop");
      go(Mode::Passive, "exit");
    } else if (now_ns - exit_start_ns_ >= to_ns(kExitDampingS)) {
      events_.push_back("exit sequence complete; publishing stopped");
      mode_ = Mode::Silent;
      finished_ = true;
    }
    return;
  }
  go(Mode::Passive, finding.reason);  // no effect, and no event, if it is Passive already
}

std::string Fsm::state_problem(const FsmInput& input) const {
  const StateSnapshot& robot = input.robot;
  const std::string last_reject = std::string("last rejected: ") + to_string(robot.last_reject);
  if (robot.wrong_mode) return last_reject;
  if (robot.reject_streak >= kMaxRejectStreak) return std::to_string(robot.reject_streak) + " rejected, " + last_reject;
  if (robot.received_ns == 0) {
    return robot.last_reject == Reject::None ? "none received" : "none valid, " + last_reject;
  }
  if (input.now_ns - robot.received_ns > kStateTimeoutNs) return "last one is " + milliseconds(input.now_ns - robot.received_ns) + " old";
  if (robot.longest_gap_ns > kStateTimeoutNs) return "gap of " + milliseconds(robot.longest_gap_ns);
  return "";
}

bool Fsm::motion_service_released(const FsmInput& input) const {
  if (!hardware_) return true;
  return input.authority.released() && input.now_ns - input.authority.checked_ns <= kAuthorityMaxAgeNs;
}

std::int64_t Fsm::target_expires_ns() const {
  const std::int64_t expires = command_state_ns_ + to_ns(kCommandTimeoutS);
  if (!first_command_pending_) return expires;
  return std::min(expires, mode_start_ns_ + to_ns(kFirstCommandTimeoutS));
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
        if (tilt(input.robot.state.quaternion) > kMaxTiltRad) {
          refuse("FixStand: bad orientation");
        } else {
          fixstand_start_q_ = input.robot.state.q;
          mode_start_ns_ = input.now_ns;
          go(Mode::FixStand, "user");
        }
      } else if (requests.rl) {
        refuse("RL: only from a finished FixStand");
      }
      break;

    case Mode::FixStand:  // the orientation has been checked in this cycle already
      if (requests.rl) {
        if (input.now_ns - mode_start_ns_ < to_ns(kFixStandDurationS)) {
          refuse("RL: FixStand not finished");
        } else {
          enter_rl(input.now_ns, "user");
        }
      }
      break;

    case Mode::RL:
    case Mode::Silent:
      break;
  }
}

void Fsm::try_to_arm(const FsmInput& input) {
  const std::string problem = state_problem(input);
  if (!problem.empty()) return refuse("arm: no valid LowState (" + problem + ")");
  if (input.robot.stop_chord) return refuse("arm: stop is pressed on the remote");
  if (!motion_service_released(input)) return refuse("arm: motion service not confirmed released");
  if (input.last_foreign_ns != 0 && input.now_ns - input.last_foreign_ns < kForeignQuietNs) {
    return refuse("arm: another LowCmd publisher");
  }
  if (arm_into_rl_ && tilt(input.robot.state.quaternion) > kMaxTiltRad) {
    return refuse("arm: bad orientation");
  }
  foreign_at_arming_ns_ = input.last_foreign_ns;
  not_released_at_arming_ns_ = input.authority.last_not_released_ns;
  armed_now_ = true;
  if (arm_into_rl_) {
    enter_rl(input.now_ns, "armed (entry rl)");
  } else {
    go(Mode::Passive, "armed");
  }
}

void Fsm::enter_rl(std::int64_t now_ns, const std::string& reason) {
  mode_start_ns_ = now_ns;
  entered_rl_ = true;
  first_command_pending_ = true;
  ++rl_entries_;
  go(Mode::RL, reason);
}

void Fsm::go(Mode mode, const std::string& reason) {
  if (mode == mode_) return;
  events_.push_back(std::string(to_string(mode_)) + " -> " + to_string(mode) + ": " + reason);
  mode_ = mode;
}

std::vector<std::string> Fsm::take_events() { return std::exchange(events_, {}); }

// ----------------------------------------------------------------------------------------------------------- command

JointCommand Fsm::command(std::int64_t now_ns, const JointArray& q_target) const {
  switch (mode_) {
    case Mode::FixStand: {
      const double elapsed_s = static_cast<double>(now_ns - mode_start_ns_) * 1e-9;
      return make_fixstand_command(config_, fixstand_start_q_, elapsed_s / kFixStandDurationS);
    }
    case Mode::RL:
      return make_policy_command(config_, q_target);
    case Mode::Passive:
    case Mode::Idle:    // Idle and Silent are never sent
    case Mode::Silent:
      break;
  }
  return make_passive_command();
}

}  // namespace g1
