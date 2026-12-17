// The control loop: one thread, 100 cycles per second, everything in order. See run_cycle() in controller.cpp.
#pragma once

#include <cstdint>
#include <string>

#include "authority.hpp"
#include "command_publisher.hpp"
#include "config.hpp"
#include "controller_log.hpp"
#include "fsm.hpp"
#include "io.hpp"
#include "operator_input.hpp"
#include "policy.hpp"

namespace g1 {

struct ControllerOptions {
  bool hardware = false;     // true: ask the motion service of the robot whether control is free
  bool arm_into_rl = false;  // simulation only
  std::string log_file;      // empty = no file
};

// Must never be destroyed once start() was called: callbacks of the SDK use it. End the program with finish_process().
class Controller {
 public:
  Controller(const Config& config, const ControllerOptions& options, Policy::Inference inference, OperatorInput& input);

  void start();  // subscribes and opens the command topic; the network must be open. Nothing is sent yet
  void run();    // the control loop; returns when the program should end
  bool lost_authority() const { return fsm_.lost_authority(); }
  std::string report() const;  // timing and counters as text

 private:
  void run_cycle();
  FsmInput read_inputs();  // without the requests of the operator
  SendResult send(const PolicyOutput& policy_output, std::int64_t foreign_seen_ns);

  const Config config_;
  const bool hardware_;
  OperatorInput& input_;

  StateReader reader_;
  CommandPublisher publisher_;
  MotionServiceMonitor motion_service_;
  Fsm fsm_;
  Policy policy_;
  ControllerLog log_;

  bool receiving_reported_ = false;
  std::uint64_t cycles_ = 0, deadline_misses_ = 0, write_errors_ = 0, discarded_targets_ = 0;
  DurationStats command_interval_, jitter_, state_age_, authority_age_, observation_, inference_, policy_step_, send_,
      cycle_;
};

}  // namespace g1
