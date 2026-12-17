// Is the robot's own motion controller switched off? Hardware mode only.
// DDS lets any number of programs command the motors, so we have to find out ourselves whether we are the only one.
// The robot's motion service is asked every 0.5 s in a separate thread, because the question blocks. Only the read-only
// CheckMode is used: this program never releases or selects a motion mode. The operator does that.
#ifndef G1_AUTHORITY_HPP
#define G1_AUTHORITY_HPP

#include <atomic>
#include <cstdint>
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

class MotionServiceMonitor {
 public:
  void start();  // starts the thread, which runs until the process ends: the monitor must never be destroyed
  AuthorityStatus latest() const;
  // AuthorityStatus::last_not_released_ns without waiting for a lock, for the check directly before a write.
  std::int64_t last_not_released_ns() const { return last_not_released_ns_; }

 private:
  mutable std::mutex mutex_;
  AuthorityStatus latest_;
  std::atomic<std::int64_t> last_not_released_ns_{0};
};

}  // namespace g1

#endif  // G1_AUTHORITY_HPP
