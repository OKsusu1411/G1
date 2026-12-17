#include "authority.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <thread>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

#include "types.hpp"

namespace g1 {

void MotionServiceMonitor::start() {
  std::thread([this] { poll(); }).detach();
}

AuthorityStatus MotionServiceMonitor::latest() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

void MotionServiceMonitor::poll() {
  std::unique_ptr<unitree::robot::b2::MotionSwitcherClient> client;  // created below, again until it works
  auto next = std::chrono::steady_clock::now();
  while (true) {
    AuthorityStatus status;
    try {
      if (!client) {
        auto created = std::make_unique<unitree::robot::b2::MotionSwitcherClient>();
        created->SetTimeout(0.2F);
        created->Init();
        client = std::move(created);
      }
      std::string form;
      status.answered = client->CheckMode(form, status.active_mode) == 0;
    } catch (...) {
      status.answered = false;
    }
    status.checked_ns = now_ns();
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      status.last_not_released_ns = status.released() ? latest_.last_not_released_ns : status.checked_ns;
      latest_ = status;
    }
    next = std::max(next + std::chrono::milliseconds(500), std::chrono::steady_clock::now());
    std::this_thread::sleep_until(next);
  }
}

}  // namespace g1
