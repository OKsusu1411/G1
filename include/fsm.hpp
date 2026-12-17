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
#pragma once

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

// Everything a decision depends on. The control loop fills it twice per cycle.
struct FsmInput {
  std::int64_t now_ns = 0;  // taken after everything else, so that no age is negative
  StateSnapshot robot;
  std::int64_t last_foreign_ns = 0;  // last LowCmd of another program; 0 = never
  AuthorityStatus authority;         // hardware only
  Requests requests;
  std::string policy_error;  // second read only: the policy step of this cycle failed
};

class Fsm {
 public:
  // `arm_into_rl`: the arm key starts RL directly. Simulation only.
  Fsm(const Config& config, bool hardware, bool arm_into_rl);

  // First decision of a cycle: faults, then the operator's requests.
  void update(const FsmInput& input);

  // Second decision, after the policy step and directly before sending: the same faults on newer inputs, and whether
  // the result of the policy step is still fresh. It never activates anything. If the cycle has just armed, any fault
  // takes the arming back before a single command was sent.
  void recheck(const FsmInput& input);

  // Tells the state machine that the command of this cycle was sent.
  void command_sent() { first_command_pending_ = false; }

  Mode mode() const { return mode_; }
  bool publishing() const { return mode_ == Mode::Passive || mode_ == Mode::FixStand || mode_ == Mode::RL; }
  bool finished() const { return finished_; }           // end the control loop
  bool lost_authority() const { return lost_authority_; }
  bool entered_rl() const { return entered_rl_; }       // RL began in this cycle: reset the policy
  int rl_entries() const { return rl_entries_; }
  // The last recheck() is valid until this time. A command that is not sent by then needs another one.
  std::int64_t decision_expires_ns() const { return decision_expires_ns_; }

  // The command of the current mode. `q_target` is used in RL only.
  JointCommand command(std::int64_t now_ns, const JointArray& q_target) const;

  // Transitions and refusals since the last call, as text.
  std::vector<std::string> take_events();

 private:
  enum class Fault { None, AuthorityLost, Exit, BadState, PolicyError, Tilted, Stop };
  struct Finding {
    Fault fault = Fault::None;
    std::string reason;
  };
  Finding first_fault(const FsmInput& input) const;  // in the order of the enum
  void react(const Finding& finding, std::int64_t now_ns);
  void operator_requests(const FsmInput& input);
  void try_to_arm(const FsmInput& input);

  std::string state_problem(const FsmInput& input) const;  // empty = the LowState is usable
  bool motion_service_released(const FsmInput& input) const;
  std::int64_t target_expires_ns() const;
  void go(Mode mode, const std::string& reason);
  void enter_rl(std::int64_t now_ns, const std::string& reason);
  void refuse(const std::string& reason) { events_.push_back("refused: " + reason); }

  const Config config_;
  const bool hardware_, arm_into_rl_;

  Mode mode_ = Mode::Idle;
  bool finished_ = false, exiting_ = false, lost_authority_ = false;
  bool armed_now_ = false;   // this cycle left Idle and has not been confirmed by recheck()
  bool entered_rl_ = false;  // this cycle entered RL
  bool first_command_pending_ = false;  // RL was entered, but none of its commands has been sent yet
  int rl_entries_ = 0;
  std::int64_t mode_start_ns_ = 0, exit_start_ns_ = 0;
  std::int64_t foreign_at_arming_ns_ = 0, not_released_at_arming_ns_ = 0;
  std::int64_t decision_expires_ns_ = 0;
  std::int64_t command_state_ns_ = 0;  // reception time of the LowState used by the policy step of this cycle
  JointArray fixstand_start_q_{};
  std::vector<std::string> events_;
};

}  // namespace g1
