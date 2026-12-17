// The state machine of the controller. It decides; it never touches DDS, threads or the clock.
//
//   Idle ──arm──> Passive ──f──> FixStand ──r (after 3 s)──> RL
//                    ^──────────────┴── stop or fault ────────┘
//   any publishing mode ── authority lost ──> Silent (nothing is sent any more, the program ends)
//   any publishing mode ── exit ──> Passive for 2 s, then the program ends
//
// Idle      sends nothing.
// Passive   damping only. No balance: a standing robot sinks down.
// FixStand  moves the joints to the default pose in 3 s. No balance: the robot must be supported.
// RL        the trained policy.
// Silent    sends nothing, for ever.
#ifndef G1_FSM_HPP
#define G1_FSM_HPP

#include <cstdint>
#include <string>
#include <vector>

#include "authority.hpp"
#include "config.hpp"
#include "io.hpp"
#include "joint_command.hpp"
#include "operator_input.hpp"

namespace g1 {

enum class Mode { Idle, Passive, FixStand, RL, Silent };
const char* to_string(Mode mode);

// Everything a decision depends on.
struct FsmInput {
  std::int64_t now_ns = 0;  // taken after everything else, so that no age is negative
  StateSnapshot robot;
  std::int64_t last_foreign_ns = 0;  // last LowCmd of another program; 0 = never
  AuthorityStatus authority;         // hardware only
  Requests requests;
};

class Fsm {
 public:
  explicit Fsm(const Config& config) : config_(config) {}

  // The safety check and the transitions, once per cycle: faults first, then the operator's requests.
  void update(const FsmInput& input);

  // The policy gave no usable target in this cycle: RL -> Passive.
  void policy_fault(const std::string& reason);

  // Directly before sending: may the command of this cycle still leave? `newest` was read after the policy step. Checks
  // only authority, stop and the age of state and command. If not, nothing is sent, and the next update() reacts.
  bool may_publish(const FsmInput& newest);

  Mode mode() const { return mode_; }
  bool publishing() const { return mode_ == Mode::Passive || mode_ == Mode::FixStand || mode_ == Mode::RL; }
  bool finished() const { return finished_; }  // end the control loop
  bool lost_authority() const { return lost_authority_; }

  // The command of the current mode. `q_target` is used in RL only.
  JointCommand command(std::int64_t now_ns, const JointArray& q_target) const;

  // Transitions and refusals since the last call, as text for the operator.
  std::vector<std::string> take_events();

 private:
  enum class Reaction { None, Damp, Exit, Silence };
  struct Fault {
    Reaction reaction = Reaction::None;
    std::string reason;
  };
  Fault first_fault(const FsmInput& input) const;
  void react(const Fault& fault, std::int64_t now_ns);
  void operator_requests(const FsmInput& input);
  void try_to_arm(const FsmInput& input);

  std::string authority_problem(const FsmInput& input) const;  // empty = only this program commands the motors
  std::string state_problem(const FsmInput& input) const;      // empty = the LowState is usable
  bool motion_service_released(const FsmInput& input) const;
  bool tilted_too_far(const RobotState& state) const;  // hardware mode only
  void go(Mode mode, const std::string& reason);
  void refuse(const std::string& reason) { events_.push_back("refused: " + reason); }

  const Config config_;

  Mode mode_ = Mode::Idle;
  bool finished_ = false, exiting_ = false, lost_authority_ = false;
  std::int64_t mode_start_ns_ = 0, exit_start_ns_ = 0;
  std::int64_t foreign_at_arming_ns_ = 0, not_released_at_arming_ns_ = 0;
  std::int64_t command_state_ns_ = 0;  // reception time of the LowState from which this cycle computes its command
  JointArray fixstand_start_q_{};
  std::vector<std::string> events_;
};

}  // namespace g1

#endif  // G1_FSM_HPP
