// Control of the motors versus the robot's own motion controller (its "motion service"). Hardware mode only.
// DDS lets any number of programs command the motors, so we have to find out ourselves whether we are the only one.
// - release_motion_service(): once at the start, after the operator's HARDWARE and after all other start checks.
// - MotionServiceMonitor: from then on the read-only CheckMode every 0.5 s, in a separate thread because the question
//   blocks. A motion service that becomes active again is a loss of authority; it is never released a second time.
// This program never selects a motion mode: giving control back to the robot's controller is done by the operator.
#ifndef G1_AUTHORITY_HPP
#define G1_AUTHORITY_HPP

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

// Asks the motion service for its mode and, if one is active, releases it with ReleaseMode, at most kReleaseAttempts
// times (the Unitree examples repeat without limit). After each ReleaseMode, CheckMode every 0.5 s until kReleaseWaitS
// have passed; the last answer can come up to 1 s later (one pause and one question).
// Only CheckMode decides, not the return code of ReleaseMode. Returns what happened, for the log. Throws, with nothing
// sent, if the service does not answer, is still active, or `abort_requested` (asked before each ReleaseMode and while
// waiting) becomes true. The robot goes limp when the service lets go of it.
// Only Controller::start() calls it; g1_diagnostics contains it unused (tests/test_no_sending_code.sh checks the calls).
inline constexpr int kReleaseAttempts = 3;
inline constexpr double kReleaseWaitS = 5.0;  // after each ReleaseMode: time for the mode to become empty
std::string release_motion_service(const std::function<bool()>& abort_requested);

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
