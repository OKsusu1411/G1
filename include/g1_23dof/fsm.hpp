// The state machine of the controller. It decides; it never touches DDS, threads or the clock.
//
//   start checks ──> FixStand ──R1 + X──> RL
//   FixStand, RL ──fault (LowState, policy)──> Passive ──L2 + Up──> FixStand
//   The emergency stop is the robot's own (L2 + F1 + B on the remote): afterwards its firmware ignores LowCmd until it
//   is restarted (seen on the robot). This program does not react to it.
//   any of these ── authority lost ──> Terminated (nothing is sent any more, the program ends)
//   any of these ── exit ──> Passive for 2 s, then Terminated
//
// Passive   damping only. No balance: a standing robot sinks down.
// FixStand  moves the joints to the default pose in 3 s. No balance: the robot must be supported.
// RL        the trained policy.
// Terminated  sends nothing, for ever: the control loop ends.
#ifndef G1_FSM_HPP
#define G1_FSM_HPP

#include <cstdint>
#include <string>
#include <vector>

#include "g1_23dof/authority.hpp"
#include "g1_23dof/config.hpp"
#include "g1_23dof/gamepad.hpp"
#include "g1_23dof/io.hpp"
#include "g1_23dof/types.hpp"

namespace g1 {

enum class Mode { Passive, FixStand, RL, Terminated };
const char* to_string(Mode mode);

// Reviewed safety values: a change needs its own evidence and review. See also kForeignQuietNs (below),
// kStateTimeoutNs (io.hpp), kAuthorityMaxAgeNs (authority.hpp) and kPassiveKd (io.hpp).
inline constexpr std::int64_t kMs = 1'000'000;                     // [ns]
inline constexpr std::int64_t kFixStandDurationNs = 3000 * kMs;    // time to the default pose
inline constexpr std::int64_t kExitDampingNs = 2000 * kMs;         // damping before the program ends

// Start: no foreign LowCmd for this long [ns], after the release of the motion service. A reviewed safety value.
inline constexpr std::int64_t kForeignQuietNs = 500'000'000;

// Everything a decision depends on.
struct FsmInput {
  std::int64_t now_ns = 0;  // taken after everything else, so that no age is negative
  StateSnapshot robot;
  std::int64_t last_foreign_ns = 0;  // last LowCmd of another program; 0 = never
  AuthorityStatus authority;         // hardware only
  Requests requests;                 // gamepad, and exit also from a signal
};

class Fsm {
 public:
  explicit Fsm(const Config& config) : config_(config) {}

  // Before the control loop: may this program begin to send? Throws if not. Afterwards the mode is FixStand, which
  // begins in the first update() from the pose read there.
  void start(const FsmInput& input);

  // The start checks alone: throws "start refused, nothing was sent: ..." if one fails. Hardware mode runs them once
  // before the release of the motion service (`after_release` false): neither the motion service nor LowCmd of others,
  // which may be the service's own; start() runs all, after the release (hardware mode).
  void check_start(const FsmInput& input, bool after_release) const;

  // The safety check and the transitions, once per cycle: faults first, then the operator's requests.
  void update(const FsmInput& input);

  // The inference failed in this cycle: RL -> Passive.
  void check_policy_fault(const std::string& reason);

  // Empty if only this program commands the motors: no foreign LowCmd and no answer other than "released" since the
  // start. Also asked by Controller::return_control() after the last cycle.
  std::string authority_problem(const FsmInput& input) const;

  Mode mode() const { return mode_; }
  bool finished() const { return mode_ == Mode::Terminated; }
  bool lost_authority() const { return lost_authority_; }

  // FixStand: straight line from the pose at entry to the default pose, reached after 3 s and held afterwards. It
  // brings the joints to the start pose of the policy; there is no balance control, the robot must be supported.
  JointArray fixstand_target(std::int64_t now_ns) const;

  // Transitions and refusals since the last call, as text for the operator.
  std::vector<std::string> take_events();

 private:
  enum class FaultStatus { None, Stale, Exit, Authority };
  struct Fault {
    FaultStatus status = FaultStatus::None;
    std::string reason;
  };
  Fault check_fault(const FsmInput& input) const;
  void react(const Fault& fault, std::int64_t now_ns);
  void operator_requests(const FsmInput& input);

  std::string state_problem(const FsmInput& input) const;  // empty = the LowState is usable
  bool motion_service_released(const FsmInput& input) const;
  void go(Mode mode, const std::string& reason);
  void refuse(const std::string& reason) { events_.push_back("refused: " + reason); }

  const Config config_;

  Mode mode_ = Mode::Passive;
  bool exiting_ = false, lost_authority_ = false;
  std::int64_t mode_start_ns_ = 0, exit_start_ns_ = 0;
  std::int64_t foreign_at_start_ns_ = 0, not_released_at_start_ns_ = 0;
  JointArray fixstand_start_q_{};
  std::vector<std::string> events_;
};

}  // namespace g1

#endif  // G1_FSM_HPP
