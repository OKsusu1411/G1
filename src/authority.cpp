#include "authority.hpp"

#include <chrono>
#include <stdexcept>
#include <thread>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

#include "types.hpp"

namespace g1 {

std::string release_motion_service(const std::function<bool()>& abort_requested) {
  using Clock = std::chrono::steady_clock;
  unitree::robot::b2::MotionSwitcherClient client;
  client.Init();
  const auto ask = [&client](std::string& mode) {  // false = no answer
    client.SetTimeout(0.5F);  // [s] a question; a longer wait would stretch kReleaseWaitS
    std::string form;
    return client.CheckMode(form, mode) == 0;
  };
  const auto refuse = [](const std::string& reason) { throw std::runtime_error(reason + "; nothing was sent"); };

  std::string mode;
  if (!ask(mode)) refuse("motion service does not answer");
  if (mode.empty()) return "motion service already released";

  const std::string first_mode = mode;
  for (int attempt = 1; attempt <= kReleaseAttempts; ++attempt) {
    if (abort_requested()) {
      refuse(attempt == 1 ? "release aborted (stop, exit or another LowCmd publisher), motion service not released"
                          : "release aborted (stop, exit or another LowCmd publisher) during the release, the robot may be limp");
    }
    client.SetTimeout(5.0F);  // [s] as in the Unitree examples: the release itself can take a moment
    client.ReleaseMode();     // its return code is not trusted: only CheckMode answers whether it worked
    const auto give_up = Clock::now() + std::chrono::duration<double>(kReleaseWaitS);
    bool answered = true;
    do {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      answered = ask(mode);
      if (answered && mode.empty()) return "motion service released (was " + first_mode + ")";
    } while (Clock::now() < give_up && !abort_requested());
    if (!answered) refuse("motion service stopped answering after ReleaseMode, the robot may be limp");
  }
  if (abort_requested()) refuse("release aborted (stop, exit or another LowCmd publisher) during the release, the robot may be limp");
  refuse("motion service still active (" + mode + ") after " + std::to_string(kReleaseAttempts) + " releases");
  return "";  // not reached
}

AuthorityStatus MotionServiceMonitor::latest() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

void MotionServiceMonitor::start() {
  auto* client = new unitree::robot::b2::MotionSwitcherClient;  // used until the process ends
  client->SetTimeout(0.2F);
  client->Init();

  std::thread([this, client] {
    std::int64_t last_not_released_ns = 0;
    auto next = std::chrono::steady_clock::now();
    while (true) {
      AuthorityStatus status;
      try {
        std::string form;
        status.answered = client->CheckMode(form, status.active_mode) == 0;
      } catch (...) {  // no usable answer counts as "not released"; it must not end a program that holds the robot
        status.answered = false;
      }
      status.checked_ns = now_ns();
      if (!status.released()) last_not_released_ns = status.checked_ns;
      status.last_not_released_ns = last_not_released_ns;
      {
        const std::lock_guard<std::mutex> lock(mutex_);
        latest_ = status;
      }
      next += std::chrono::milliseconds(500);
      std::this_thread::sleep_until(next);
    }
  }).detach();
}

}  // namespace g1
