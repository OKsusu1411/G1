#include "authority.hpp"

#include <chrono>
#include <stdexcept>
#include <thread>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

#include "types.hpp"

namespace g1 {

namespace {

using Clock = std::chrono::steady_clock;

// Asks `done` every 0.5 s until it is true or kServiceWaitS have passed (or `abort_requested`).
bool wait_for(const std::function<bool()>& done, const std::function<bool()>& abort_requested = [] { return false; }) {
  const auto give_up = Clock::now() + std::chrono::duration<double>(kServiceWaitS);
  do {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (done()) return true;
  } while (Clock::now() < give_up && !abort_requested());
  return false;
}

// CheckMode; false = no answer.
bool ask_mode(unitree::robot::b2::MotionSwitcherClient& client, std::string& mode) {
  client.SetTimeout(0.5F);  // [s] a question; a longer wait would stretch kServiceWaitS
  std::string form;
  return client.CheckMode(form, mode) == 0;
}

}  // namespace

std::string release_motion_service(const std::function<bool()>& abort_requested) {
  unitree::robot::b2::MotionSwitcherClient client;
  client.Init();
  const auto refuse = [](const std::string& reason) { throw std::runtime_error(reason + "; nothing was sent"); };

  std::string mode;
  if (!ask_mode(client, mode)) refuse("motion service does not answer");
  if (mode.empty()) return "";

  const std::string first_mode = mode;
  for (int attempt = 1; attempt <= kServiceAttempts; ++attempt) {
    if (abort_requested()) {
      refuse(attempt == 1 ? "release aborted (stop, exit or another LowCmd publisher), motion service not released"
                          : "release aborted (stop, exit or another LowCmd publisher) during the release, the robot may be limp");
    }
    client.SetTimeout(5.0F);  // [s] as in the Unitree examples: the release itself can take a moment
    client.ReleaseMode();     // its return code is not trusted: only CheckMode answers whether it worked
    bool answered = true;
    if (wait_for([&] { answered = ask_mode(client, mode); return answered && mode.empty(); }, abort_requested)) {
      return first_mode;
    }
    if (!answered) refuse("motion service stopped answering after ReleaseMode, the robot may be limp");
  }
  if (abort_requested()) refuse("release aborted (stop, exit or another LowCmd publisher) during the release, the robot may be limp");
  refuse("motion service still active (" + mode + ") after " + std::to_string(kServiceAttempts) + " releases");
  return "";  // not reached
}

std::string return_motion_service(const std::string& mode) {
  unitree::robot::b2::MotionSwitcherClient switcher;
  switcher.Init();
  const auto fail = [](const std::string& reason) { throw std::runtime_error(reason); };

  std::string active;
  if (!ask_mode(switcher, active)) fail("motion service does not answer");
  if (!active.empty()) fail("a motion mode is already active (" + active + "), left as it is");
  switcher.SetTimeout(5.0F);  // [s] like ReleaseMode
  const int32_t selected = switcher.SelectMode(mode);
  if (!wait_for([&] { return ask_mode(switcher, active) && active == mode; })) {
    fail("SelectMode(" + mode + ") returned " + std::to_string(selected) + ", but CheckMode reports '" + active + "'");
  }

  // Damping at once: the state the locomotion service starts in is not known.
  unitree::robot::g1::LocoClient loco;
  loco.Init();
  int fsm_id = -1;
  std::string last;
  for (int attempt = 1; attempt <= kServiceAttempts; ++attempt) {
    loco.SetTimeout(5.0F);
    const int32_t damped = loco.Damp();
    const auto damping = [&] {
      loco.SetTimeout(0.5F);
      return loco.GetFsmId(fsm_id) == 0 && fsm_id == kDampFsmId;
    };
    if (wait_for(damping)) {
      return "control returned to the motion service (" + mode + "), damping (SelectMode " + std::to_string(selected) +
             ", Damp " + std::to_string(damped) + ", FSM " + std::to_string(fsm_id) + ")";
    }
    last = "Damp returned " + std::to_string(damped) + ", FSM " + std::to_string(fsm_id);
  }
  fail("motion service " + mode + " is active, but damping is not confirmed after " + std::to_string(kServiceAttempts) +
       " Damp (" + last + ")");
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
