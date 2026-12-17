#include "fsm.hpp"

#include <algorithm>
#include <utility>

namespace g1 {

// Reviewed safety values: a change needs its own evidence and review. See also kStateTimeoutNs (io.hpp),
// kAuthorityMaxAgeNs (authority.hpp) and kPassiveKd (joint_command.cpp).
constexpr std::int64_t kMs = 1'000'000;  // [ns]
constexpr double kMaxTiltRad = 1;                           // hardware, FixStand and RL: more tilt than this is a fault
constexpr int kMaxRejectStreak = 3;                         // this many invalid LowStates in a row are a fault
constexpr std::int64_t kFixStandDurationNs = 3000 * kMs;    // time to the default pose; RL is possible afterwards
constexpr std::int64_t kExitDampingNs = 2000 * kMs;         // damping before the program ends
constexpr std::int64_t kCommandTimeoutNs = 30 * kMs;        // an RL command is not sent if its robot state is older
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

// ------------------------------------------------------------------------------------------------------- one cycle

void Fsm::update(const FsmInput& input) {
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

void Fsm::policy_fault(const std::string& reason) { go(Mode::Passive, "policy fault: " + reason); }

bool Fsm::may_publish(const FsmInput& newest) {
  if (!authority_problem(newest).empty()) return false;  // not even damping
  if (mode_ == Mode::Passive) return true;               // damping is right whatever the robot or the operator does

  if (newest.requests.stop || newest.requests.exit || newest.robot.stop_chord) return false;
  if (newest.now_ns - newest.robot.received_ns > kStateTimeoutNs) return false;

  // The policy step took too long. The next update() cannot see this, because it starts from a new robot state. So the
  // reaction has to come from here, unlike for the reasons above.
  if (mode_ == Mode::RL && newest.now_ns - command_state_ns_ > kCommandTimeoutNs) {
    policy_fault("command older than 30 ms");
    return false;
  }
  return true;
}

// ------------------------------------------------------------------------------------------------------------ faults

// The order is the priority. It follows from what is still allowed: without authority not even damping may be sent,
// and an exit must not be held up by anything else. All later faults lead to damping, so their order only decides
// which reason is reported.
Fsm::Fault Fsm::first_fault(const FsmInput& input) const {
  // 1. This program is no longer the only one that commands the motors.
  const std::string rival = authority_problem(input);
  if (!rival.empty()) return {Reaction::Silence, rival};

  // 2. Exit. Once begun, the damping goes on whatever the robot state is.
  if (input.requests.exit || exiting_) return {Reaction::Exit, "exit"};

  // 3. The robot state cannot be trusted.
  const std::string problem = state_problem(input);
  if (!problem.empty()) return {Reaction::Damp, "LowState: " + problem};

  // 4. The robot is falling. Passive stays possible in any orientation.
  const bool active = mode_ == Mode::FixStand || mode_ == Mode::RL;
  if (active && tilted_too_far(input.robot.state)) return {Reaction::Damp, "bad orientation"};

  // 5. The operator's stop.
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

// Both are compared with the times at arming, not by age: one foreign command, or one answer other than "released", is
// enough, even if it was over before anybody looked.
std::string Fsm::authority_problem(const FsmInput& input) const {
  if (input.last_foreign_ns != foreign_at_arming_ns_) return "another LowCmd publisher";
  if (!motion_service_released(input) || input.authority.last_not_released_ns != not_released_at_arming_ns_) {
    return "motion service not confirmed released";
  }
  return "";
}

std::string Fsm::state_problem(const FsmInput& input) const {
  const StateSnapshot& robot = input.robot;
  if (robot.wrong_mode) return "wrong mode_machine or mode_pr";
  if (robot.reject_streak >= kMaxRejectStreak) return std::string("invalid messages, ") + to_string(robot.last_reject);
  if (robot.received_ns == 0) return "none received";
  // The gap finds an interruption that was already over when this cycle looked.
  const std::int64_t longest_silence = std::max(input.now_ns - robot.received_ns, robot.longest_gap_ns);
  if (longest_silence > kStateTimeoutNs) return "no valid message for 20 ms";
  return "";
}

bool Fsm::motion_service_released(const FsmInput& input) const {
  if (!config_.hardware) return true;
  return input.authority.released() && input.now_ns - input.authority.checked_ns <= kAuthorityMaxAgeNs;
}

// Simulation has no limit: a policy for falling or getting up must be able to work there in any orientation. The robot
// keeps it until other protection (emergency stop, support) has been verified.
bool Fsm::tilted_too_far(const RobotState& state) const {
  return config_.hardware && tilt(state.quaternion) > kMaxTiltRad;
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
        if (tilted_too_far(input.robot.state)) return refuse("FixStand: bad orientation");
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
