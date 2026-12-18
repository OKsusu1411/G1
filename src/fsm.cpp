#include "fsm.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace g1 {

// Reviewed safety values: a change needs its own evidence and review. See also kForeignQuietNs (fsm.hpp),
// kStateTimeoutNs (io.hpp), kAuthorityMaxAgeNs (authority.hpp) and kPassiveKd (command_publisher.cpp).
constexpr std::int64_t kMs = 1'000'000;                     // [ns]
constexpr double kMaxTiltRad = 1;                           // FixStand and RL: more tilt than this is a fault
constexpr std::int64_t kFixStandDurationNs = 3000 * kMs;    // time to the default pose
constexpr std::int64_t kExitDampingNs = 2000 * kMs;         // damping before the program ends

const char* to_string(Mode mode) {
  switch (mode) {
    case Mode::Passive: return "Passive";
    case Mode::FixStand: return "FixStand";
    case Mode::RL: return "RL";
    case Mode::Silent: return "SILENT";
  }
  return "?";
}

// ---------------------------------------------------------------------------------------------------- start checks

// The times of the last foreign command and of the last answer "not released" are remembered: from now on any later one
// is a loss of authority.
void Fsm::check_start(const FsmInput& input, bool after_release) const {
  const auto refuse_start = [](const std::string& reason) {
    throw std::runtime_error("start refused, nothing was sent: " + reason);
  };
  if (input.requests.exit) refuse_start("exit requested");
  const std::string problem = state_problem(input);
  if (!problem.empty()) refuse_start("LowState: " + problem);
  if (input.requests.stop) refuse_start("stop is pressed");
  if (!after_release) return;
  // Before the release a LowCmd may come from the motion service itself (seen on the robot: about 1 kHz while mode "ai"
  // is active, also in zero torque). Whoever sends it, it must have stopped once the service is released.
  if (!motion_service_released(input)) refuse_start("motion service not confirmed released");
  if (input.last_foreign_ns != 0 && input.now_ns - input.last_foreign_ns < kForeignQuietNs) refuse_start("another LowCmd publisher");
}

void Fsm::start(const FsmInput& input) {
  check_start(input, true);
  foreign_at_start_ns_ = input.last_foreign_ns;
  not_released_at_start_ns_ = input.authority.last_not_released_ns;

  // The first mode is FixStand, with the same entry condition as from Passive. Its pose and time are taken in the first
  // cycle (update()), so that a delay before that cycle does not shorten the ramp. RL needs the operator's R1 + X.
  if (tilted_too_far(input.robot.state)) {
    events_.push_back("start checks passed, Passive: damping is being sent (FixStand refused: bad orientation)");
    return;
  }
  mode_start_ns_ = 0;  // = the first FixStand has not begun yet
  mode_ = Mode::FixStand;
  events_.push_back("start checks passed, FixStand: moving to the default pose");
}

// ------------------------------------------------------------------------------------------------------- one cycle

void Fsm::update(const FsmInput& input) {
  if (mode_ == Mode::FixStand && mode_start_ns_ == 0) {  // the first cycle after the start: from the newest valid pose
    fixstand_start_q_ = input.robot.state.q;
    mode_start_ns_ = input.now_ns;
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

  if (newest.requests.stop || newest.requests.exit) return false;
  return newest.now_ns - newest.robot.received_ns <= kStateTimeoutNs;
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
  if (input.requests.stop) return {Reaction::Damp, "user stop"};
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
      }
      break;
  }
}

// Both are compared with the times at the start, not by age: one foreign command, or one answer other than "released",
// is enough, even if it was over before anybody looked.
std::string Fsm::authority_problem(const FsmInput& input) const {
  if (input.last_foreign_ns != foreign_at_start_ns_) return "another LowCmd publisher";
  if (!motion_service_released(input) || input.authority.last_not_released_ns != not_released_at_start_ns_) {
    return "motion service not confirmed released";
  }
  return "";
}

std::string Fsm::state_problem(const FsmInput& input) const {
  const StateSnapshot& robot = input.robot;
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
    case Mode::Passive:
      if (requests.fixstand) {
        if (tilted_too_far(input.robot.state)) return refuse("FixStand: bad orientation");
        fixstand_start_q_ = input.robot.state.q;  // start where the joints are, so that the command does not jump
        mode_start_ns_ = input.now_ns;
        go(Mode::FixStand, "user");
      } else if (requests.rl) {
        refuse("RL: only from FixStand");
      }
      break;

    case Mode::FixStand:
      if (requests.rl) {
        go(Mode::RL, "user");
      }
      break;

    case Mode::RL:
    case Mode::Silent:
      break;
  }
}

void Fsm::go(Mode mode, const std::string& reason) {
  if (mode == mode_) return;
  events_.push_back(std::string(to_string(mode_)) + " -> " + to_string(mode) + ": " + reason);
  mode_ = mode;
}

std::vector<std::string> Fsm::take_events() { return std::exchange(events_, {}); }

// ----------------------------------------------------------------------------------------------------------- command

JointArray Fsm::fixstand_target(std::int64_t now_ns) const {
  const double elapsed = static_cast<double>(now_ns - mode_start_ns_) / static_cast<double>(kFixStandDurationNs);
  const double p = std::clamp(elapsed, 0.0, 1.0);  // 0 = pose at entry, 1 = default pose
  JointArray q_target{};
  for (int i = 0; i < kJoints; ++i) {
    q_target[i] = static_cast<float>((1 - p) * fixstand_start_q_[i] + p * config_.default_joint_pos[i]);
  }
  return q_target;
}

}  // namespace g1
