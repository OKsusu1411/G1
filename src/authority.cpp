#include "authority.hpp"

#include <chrono>
#include <thread>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

#include "types.hpp"

namespace g1 {

AuthorityStatus MotionServiceMonitor::latest() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

void MotionServiceMonitor::start() {
  auto* client = new unitree::robot::b2::MotionSwitcherClient;  // used until the process ends
  client->SetTimeout(0.2F);
  client->Init();

  std::thread([this, client] {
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
      if (!status.released()) last_not_released_ns_ = status.checked_ns;  // before the lock, for the check at the write
      status.last_not_released_ns = last_not_released_ns_;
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
