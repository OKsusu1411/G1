// Release of the motion service and its monitor, against a fake motion_switcher service on DDS domain 1 / lo.
// The fake answers CheckMode with the first of its active modes, or with an error; each ReleaseMode removes one mode,
// after a delay.
#include <chrono>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <unitree/robot/b2/motion_switcher/motion_switcher_api.hpp>
#include <unitree/robot/server/server.hpp>

#include "authority.hpp"
#include "check.hpp"
#include "io.hpp"

using namespace g1;
namespace b2 = unitree::robot::b2;

namespace {

class FakeMotionService : public unitree::robot::Server {
 public:
  FakeMotionService() : Server(b2::MOTION_SWITCHER_SERVICE_NAME) {}

  void Init() override {
    SetApiVersion(b2::MOTION_SWITCHER_API_VERSION);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(b2::MOTION_SWITCHER_API_ID_CHECK_MODE, &FakeMotionService::check_mode);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(b2::MOTION_SWITCHER_API_ID_RELEASE_MODE, &FakeMotionService::release_mode);
  }

  // modes: active modes, first = the one reported; releases_work: a ReleaseMode removes one; delay: until it takes
  // effect; answer: CheckMode answers at all, and still after a ReleaseMode
  enum class Answer { Always, Never, NotAfterRelease };
  void set(std::deque<std::string> modes, bool releases_work, std::chrono::milliseconds delay,
           Answer answer = Answer::Always) {
    const std::lock_guard<std::mutex> lock(mutex_);
    modes_ = std::move(modes);
    releases_work_ = releases_work;
    delay_ = delay;
    answer_ = answer;
    releases_ = 0;
  }
  int releases() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return releases_;
  }

 private:
  int32_t check_mode(const std::string&, std::string& data) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (answer_ == Answer::Never || (answer_ == Answer::NotAfterRelease && releases_ > 0)) return 3104;  // an error code
    if (release_at_ != Clock::time_point{} && Clock::now() >= release_at_) {
      if (!modes_.empty()) modes_.pop_front();
      release_at_ = {};
    }
    b2::JsonizeModeName answer;
    answer.name = modes_.empty() ? "" : modes_.front();
    answer.form = "0";
    data = unitree::common::ToJsonString(answer);
    return 0;
  }
  int32_t release_mode(const std::string&, std::string& data) {
    const std::lock_guard<std::mutex> lock(mutex_);
    ++releases_;
    if (releases_work_) release_at_ = Clock::now() + delay_;
    data = "{}";
    return 0;
  }

  using Clock = std::chrono::steady_clock;
  mutable std::mutex mutex_;
  std::deque<std::string> modes_;
  bool releases_work_ = true;
  Answer answer_ = Answer::Always;
  std::chrono::milliseconds delay_{0};
  Clock::time_point release_at_{};
  int releases_ = 0;
};

}  // namespace

int main() {
  open_simulation_network();

  // No motion service at all: refused, and no release was attempted
  const auto never = [] { return false; };
  CHECK_REFUSED(release_motion_service(never), "motion service does not answer; nothing was sent");

  auto& service = *new FakeMotionService;  // never destroyed: the SDK keeps using it
  service.Init();
  service.Start(false);
  std::this_thread::sleep_for(std::chrono::milliseconds(500));  // discovery

  // Already released: nothing to do
  service.set({}, true, std::chrono::milliseconds(0));
  CHECK(release_motion_service(never) == "motion service already released");
  CHECK(service.releases() == 0);

  // The service answers CheckMode with an error: refused, no ReleaseMode
  using Answer = FakeMotionService::Answer;
  service.set({"ai"}, true, std::chrono::milliseconds(0), Answer::Never);
  CHECK_REFUSED(release_motion_service(never), "motion service does not answer; nothing was sent");
  CHECK(service.releases() == 0);

  // No answer after the ReleaseMode: refused after the first, no second ReleaseMode
  service.set({"ai"}, true, std::chrono::milliseconds(10000), Answer::NotAfterRelease);
  CHECK_REFUSED(release_motion_service(never), "motion service stopped answering after ReleaseMode");
  CHECK(service.releases() == 1);

  // An abort (stop, exit, another LowCmd publisher) before the first ReleaseMode: none is sent
  service.set({"ai"}, true, std::chrono::milliseconds(0));
  CHECK_REFUSED(release_motion_service([] { return true; }), "release aborted (stop, exit or another LowCmd publisher), motion service not released");
  CHECK(service.releases() == 0);

  // An abort while waiting for the first ReleaseMode to take effect: no second one, the wait ends early
  service.set({"ai"}, false, std::chrono::milliseconds(0));
  const auto abort_at = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  const auto aborted_start = std::chrono::steady_clock::now();
  CHECK_REFUSED(release_motion_service([abort_at] { return std::chrono::steady_clock::now() > abort_at; }),
                "release aborted (stop, exit or another LowCmd publisher) during the release, the robot may be limp");
  CHECK(service.releases() == 1);
  CHECK(std::chrono::steady_clock::now() - aborted_start < std::chrono::seconds(3));

  // One active mode, released at once
  service.set({"ai"}, true, std::chrono::milliseconds(0));
  CHECK(release_motion_service(never) == "motion service released (was ai)");
  CHECK(service.releases() == 1);

  // The release takes 2 s to show: still one ReleaseMode
  service.set({"ai"}, true, std::chrono::milliseconds(2000));
  CHECK(release_motion_service(never) == "motion service released (was ai)");
  CHECK(service.releases() == 1);

  // Two modes on top of each other: two releases
  service.set({"ai", "normal"}, true, std::chrono::milliseconds(0));
  CHECK(release_motion_service(never) == "motion service released (was ai)");
  CHECK(service.releases() == 2);

  // The service does not let go: refused after kReleaseAttempts, no more
  const auto refused_start = std::chrono::steady_clock::now();
  service.set({"ai"}, false, std::chrono::milliseconds(0));
  CHECK_REFUSED(release_motion_service(never), "motion service still active (ai) after 3 releases; nothing was sent");
  CHECK(service.releases() == kReleaseAttempts);
  const double refused_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - refused_start).count();
  CHECK(refused_s >= kReleaseAttempts * kReleaseWaitS - 0.1 && refused_s < kReleaseAttempts * (kReleaseWaitS + 1));

  // After the release the monitor sees "released"; an operator who activates the motion service again is seen within
  // 1 s, and the program does not release it a second time
  service.set({}, true, std::chrono::milliseconds(0));
  MotionServiceMonitor monitor;
  monitor.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(1200));
  CHECK(monitor.latest().released() && monitor.latest().last_not_released_ns == 0);
  service.set({"ai"}, true, std::chrono::milliseconds(0));
  std::this_thread::sleep_for(std::chrono::milliseconds(1200));
  const AuthorityStatus active = monitor.latest();
  CHECK(!active.released() && active.active_mode == "ai" && active.last_not_released_ns != 0);
  CHECK(service.releases() == 0);

  std::printf("test_authority: %d checks, %d failures\n", g_checks, g_failures);
  finish_process(g_failures == 0 ? 0 : 1);
}
