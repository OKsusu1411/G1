// Control of the motors versus the robot's own motion controller (its "motion service"). Hardware mode only.
// DDS lets any number of programs command the motors, so we have to find out ourselves whether we are the only one.
// - release_motion_service(): once at the start, after the operator's HARDWARE and the start checks that come before
//   it. Until the release, LowCmd may come from the motion service itself; afterwards none may come any more.
// - MotionServiceMonitor: from then on the read-only CheckMode every 0.5 s, in a separate thread because the question
//   blocks. A motion service that becomes active again is a loss of authority; it is never released a second time.
// - return_motion_service(): once at a normal end (Select, Ctrl-C, SIGTERM, SIGHUP), after the last LowCmd.
// None of them is called in the control loop. Each step is confirmed by asking the service, not by return codes.
#ifndef G1_AUTHORITY_HPP
#define G1_AUTHORITY_HPP

#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>

namespace g1 {

inline constexpr std::int64_t kAuthorityMaxAgeNs = 1'000'000'000;  // an older answer does not count. Reviewed value

struct AuthorityStatus {
  std::int64_t checked_ns = 0;  // time of the last answer or failure; 0 = never asked
  bool answered = false;        // the service answered
  std::string active_mode;      // name of the active motion mode; empty = none
  std::int64_t last_not_released_ns = 0;  // last time the answer was not "released"; 0 = never
  bool released() const { return answered && active_mode.empty(); }
};

inline constexpr int kServiceAttempts = 3;    // ReleaseMode and Damp at most this often (Unitree examples: no limit)
inline constexpr double kServiceWaitS = 5.0;  // after each call: time for the service to show the change
inline constexpr int kDampFsmId = 1;          // the locomotion service's damping state: Damp(), the remote's L2 + B
inline constexpr std::chrono::milliseconds kPoll(100);  // return_motion_service(): interval of the questions

// Asks the motion service for its mode and, if one is active, releases it with ReleaseMode, at most kServiceAttempts
// times. After each ReleaseMode, CheckMode every 0.5 s until kServiceWaitS have passed; the last answer can come up to
// 1 s later (one pause and one question). Only CheckMode decides, not the return code of ReleaseMode. Returns the name
// of the released mode, empty if none was active. Throws, with nothing sent, if the service does not answer, is still
// active, or `abort_requested` (asked before each ReleaseMode and while waiting) becomes true. The robot goes limp when
// the service lets go of it. Only Controller::start() calls it.
std::string release_motion_service(const std::function<bool()>& abort_requested);

// Gives the motors back after the last LowCmd: SelectMode(`mode`), the mode released at the start, confirmed by
// CheckMode; then at once Damp(), confirmed by GetFsmId == kDampFsmId while CheckMode still reports `mode`, at most
// kServiceAttempts times; answers are polled every 0.1 s. The robot is put into damping and never into the walking
// state it had before. Returns what happened, for the log. Throws with the reason if a step is not confirmed, a mode is
// already active (it is left as it is), the active mode changes, or `rival_appeared` (a foreign LowCmd) is true right
// before the selection; afterwards the service may send LowCmd itself. Then nothing else is selected and the operator
// must recover by hand. Only Controller::return_control() calls it. g1_diagnostics contains both functions
// unused (tests/test_no_sending_code.sh checks the calls).
std::string return_motion_service(const std::string& mode, const std::function<bool()>& rival_appeared);

class MotionServiceMonitor {
 public:
  void start();  // starts the thread, which runs until the process ends: the monitor must never be destroyed
  AuthorityStatus latest() const;

 private:
  mutable std::mutex mutex_;
  AuthorityStatus latest_;
};

}  // namespace g1

#endif  // G1_AUTHORITY_HPP
