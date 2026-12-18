// release_motion_service(), see authority.hpp. Not in g1_base, so that the read-only g1_diagnostics cannot contain it.
#include <chrono>
#include <stdexcept>
#include <thread>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

#include "authority.hpp"

namespace g1 {

std::string release_motion_service() {
  using Clock = std::chrono::steady_clock;
  unitree::robot::b2::MotionSwitcherClient client;
  client.SetTimeout(5.0F);  // [s] per call, as in the Unitree examples; the release itself can take a moment
  client.Init();

  std::string form;
  std::string mode;
  if (client.CheckMode(form, mode) != 0) throw std::runtime_error("motion service does not answer; nothing was sent");
  if (mode.empty()) return "motion service already released";

  const std::string first_mode = mode;
  for (int attempt = 1; attempt <= kReleaseAttempts; ++attempt) {
    client.ReleaseMode();  // its return code is not trusted: only the next CheckMode answers whether it worked
    const auto give_up = Clock::now() + std::chrono::duration<double>(kReleaseWaitS);
    do {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      if (client.CheckMode(form, mode) != 0) mode = "(no answer)";
    } while (!mode.empty() && Clock::now() < give_up);
    if (mode.empty()) return "motion service released (was " + first_mode + ")";
  }
  throw std::runtime_error("motion service still active (" + mode + ") after " + std::to_string(kReleaseAttempts) +
                           " releases; nothing was sent");
}

}  // namespace g1
