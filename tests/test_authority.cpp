// Release, monitor and return of the motion service, against fake motion_switcher and locomotion ("sport") services
// on DDS domain 1 / lo. Argument: release or return.
// The fake motion service answers CheckMode with the first of its active modes, or with an error; each ReleaseMode
// removes one mode, after a delay; SelectMode makes the selected mode the active one, if selection works. On request it
// sends LowCmd at 1 kHz while a mode is active, as the robot's motion service was seen to do. A CommandPublisher
// notices foreign LowCmd, as in the controller.
#include <chrono>
#include <cstdio>
#include <deque>
#include <functional>
#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <unitree/robot/b2/motion_switcher/motion_switcher_api.hpp>
#include <unitree/robot/g1/loco/g1_loco_api.hpp>
#include <unitree/robot/go2/public/jsonize_type.hpp>
#include <unitree/robot/server/server.hpp>
#include <vector>

#include "authority.hpp"
#include "check.hpp"
#include "command_publisher.hpp"
#include "fsm.hpp"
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
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(b2::MOTION_SWITCHER_API_ID_SELECT_MODE, &FakeMotionService::select_mode);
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
    selected_.clear();
    selects_work_ = true;
    sends_lowcmd_ = false;
  }
  void sends_lowcmd() {  // from now on LowCmd at 1 kHz while a mode is active
    const std::lock_guard<std::mutex> lock(mutex_);
    sends_lowcmd_ = true;
  }
  bool sending() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return sends_lowcmd_ && !modes_.empty();
  }
  void selection_fails() {
    const std::lock_guard<std::mutex> lock(mutex_);
    selects_work_ = false;
  }
  int releases() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return releases_;
  }
  std::vector<std::string> selected() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return selected_;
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
  int32_t select_mode(const std::string& parameter, std::string& data) {
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      b2::JsonizeModeName request;
      unitree::common::FromJsonString(parameter, request);
      selected_.push_back(request.name);
      if (selects_work_) modes_ = {request.name};
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // answers late: its LowCmd is already on the way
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
  std::vector<std::string> selected_;
  bool selects_work_ = true;
  bool sends_lowcmd_ = false;
};

// The robot's locomotion service: GetFsmId and SetFsmId (Damp() = SetFsmId(1)).
class FakeLocoService : public unitree::robot::Server {
 public:
  FakeLocoService() : Server(unitree::robot::g1::LOCO_SERVICE_NAME) {}

  void Init() override {
    SetApiVersion(unitree::robot::g1::LOCO_API_VERSION);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(unitree::robot::g1::ROBOT_API_ID_LOCO_GET_FSM_ID, &FakeLocoService::get_fsm_id);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(unitree::robot::g1::ROBOT_API_ID_LOCO_SET_FSM_ID, &FakeLocoService::set_fsm_id);
  }

  // fsm_id: the state it starts in; works: a SetFsmId takes effect; answers: it answers at all
  void set(int fsm_id, bool works, bool answers = true) {
    const std::lock_guard<std::mutex> lock(mutex_);
    fsm_id_ = fsm_id;
    works_ = works;
    answers_ = answers;
    requested_.clear();
    on_set_ = [] {};
    on_get_ = [] {};
  }
  void on_set(std::function<void()> action) {  // runs at every SetFsmId, after it
    const std::lock_guard<std::mutex> lock(mutex_);
    on_set_ = std::move(action);
  }
  void on_get(std::function<void()> action) {  // runs at every GetFsmId, before its answer
    const std::lock_guard<std::mutex> lock(mutex_);
    on_get_ = std::move(action);
  }
  std::vector<int> requested() const {  // every SetFsmId
    const std::lock_guard<std::mutex> lock(mutex_);
    return requested_;
  }

 private:
  int32_t get_fsm_id(const std::string&, std::string& data) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!answers_) return 3104;
    on_get_();
    unitree::robot::go2::JsonizeDataInt answer;
    answer.data = fsm_id_;
    data = unitree::common::ToJsonString(answer);
    return 0;
  }
  int32_t set_fsm_id(const std::string& parameter, std::string& data) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!answers_) return 3104;
    unitree::robot::go2::JsonizeDataInt request;
    unitree::common::FromJsonString(parameter, request);
    requested_.push_back(request.data);
    if (works_) fsm_id_ = request.data;
    on_set_();
    data = "{}";
    return 0;
  }

  mutable std::mutex mutex_;
  int fsm_id_ = 0;
  bool works_ = true;
  bool answers_ = true;
  std::vector<int> requested_;
  std::function<void()> on_set_ = [] {};
  std::function<void()> on_get_ = [] {};
};

// Never destroyed: the SDK keeps using them.
FakeMotionService& start_motion_service() {
  auto& service = *new FakeMotionService;
  service.Init();
  service.Start(false);
  auto& lowcmd = *new unitree::robot::ChannelPublisher<LowCmdMsg>(kLowCmdTopic);
  lowcmd.InitChannel();
  std::thread([&service, &lowcmd] {
    while (true) {
      if (service.sending()) lowcmd.Write(LowCmdMsg{});
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }).detach();
  return service;
}

// Another program that commands the motors, at 1 kHz while `on`.
std::atomic<bool>& start_other_program() {
  auto& on = *new std::atomic<bool>{false};
  auto& lowcmd = *new unitree::robot::ChannelPublisher<LowCmdMsg>(kLowCmdTopic);
  lowcmd.InitChannel();
  std::thread([&on, &lowcmd] {
    while (true) {
      if (on) lowcmd.Write(LowCmdMsg{});
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }).detach();
  return on;
}

CommandPublisher& start_observer() {  // the controller's view of foreign LowCmd
  auto& observer = *new CommandPublisher;
  observer.start();
  return observer;
}

std::int64_t quiet_ns(const CommandPublisher& observer) { return now_ns() - observer.last_foreign_ns(); }

// ------------------------------------------------------------------------------------------------------------ release
void release() {

  // No motion service at all: refused, and no release was attempted
  const auto never = [] { return false; };
  CHECK_REFUSED(release_motion_service(never), "motion service does not answer; nothing was sent");

  auto& service = start_motion_service();
  std::this_thread::sleep_for(std::chrono::milliseconds(500));  // discovery

  // Already released: nothing to do
  service.set({}, true, std::chrono::milliseconds(0));
  CHECK(release_motion_service(never).empty());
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

  // An abort (stop, exit) before the first ReleaseMode: none is sent
  service.set({"ai"}, true, std::chrono::milliseconds(0));
  CHECK_REFUSED(release_motion_service([] { return true; }), "release aborted (stop or exit), motion service not released");
  CHECK(service.releases() == 0);

  // An abort while waiting for the first ReleaseMode to take effect: no second one, the wait ends early
  service.set({"ai"}, false, std::chrono::milliseconds(0));
  const auto abort_at = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  const auto aborted_start = std::chrono::steady_clock::now();
  CHECK_REFUSED(release_motion_service([abort_at] { return std::chrono::steady_clock::now() > abort_at; }),
                "release aborted (stop or exit) during the release, the robot may be limp");
  CHECK(service.releases() == 1);
  CHECK(std::chrono::steady_clock::now() - aborted_start < std::chrono::seconds(3));

  // One active mode, released at once
  service.set({"ai"}, true, std::chrono::milliseconds(0));
  CHECK(release_motion_service(never) == "ai");
  CHECK(service.releases() == 1);

  // The release takes 2 s to show: still one ReleaseMode
  service.set({"ai"}, true, std::chrono::milliseconds(2000));
  CHECK(release_motion_service(never) == "ai");
  CHECK(service.releases() == 1);

  // The service sends LowCmd while it is active, as on the robot: the release goes on (the controller aborts it only for
  // a stop or an exit), and afterwards the LowCmd has stopped for longer than the start check after the release needs
  // (2 s listen in Controller::start)
  auto& observer = start_observer();
  service.set({"ai"}, true, std::chrono::milliseconds(1000));
  service.sends_lowcmd();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK(quiet_ns(observer) < 100'000'000);  // seen as foreign
  CHECK(release_motion_service(never) == "ai");
  std::this_thread::sleep_for(std::chrono::seconds(2));
  CHECK(quiet_ns(observer) >= kForeignQuietNs);

  // Another program sends as well: after the release its LowCmd goes on, so the start check after it refuses
  auto& other_program = start_other_program();
  service.set({"ai"}, true, std::chrono::milliseconds(0));
  service.sends_lowcmd();
  other_program = true;
  CHECK(release_motion_service(never) == "ai");
  std::this_thread::sleep_for(std::chrono::seconds(2));
  CHECK(quiet_ns(observer) < kForeignQuietNs);
  other_program = false;

  // Two modes on top of each other: two releases
  service.set({"ai", "normal"}, true, std::chrono::milliseconds(0));
  CHECK(release_motion_service(never) == "ai");
  CHECK(service.releases() == 2);

  // The service does not let go: refused after kServiceAttempts, no more
  const auto refused_start = std::chrono::steady_clock::now();
  service.set({"ai"}, false, std::chrono::milliseconds(0));
  CHECK_REFUSED(release_motion_service(never), "motion service still active (ai) after 3 releases; nothing was sent");
  CHECK(service.releases() == kServiceAttempts);
  const double refused_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - refused_start).count();
  CHECK(refused_s >= kServiceAttempts * kServiceWaitS - 0.1 && refused_s < kServiceAttempts * (kServiceWaitS + 1));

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
}

// ------------------------------------------------------------------------------------------------------------- return
void give_back() {
  using std::chrono::milliseconds;
  using Answer = FakeMotionService::Answer;
  const std::vector<int> damp{kDampFsmId};
  const auto no_rival = [] { return false; };

  // No motion service at all: fails, nothing selected
  CHECK_REFUSED(return_motion_service("ai", no_rival), "motion service does not answer");

  auto& service = start_motion_service();
  auto& loco = *new FakeLocoService;
  loco.Init();
  loco.Start(false);
  std::this_thread::sleep_for(milliseconds(500));  // discovery

  // Normal end: the released mode is selected again, then damping, whatever state the service starts in
  for (int start_state : {0, 500}) {  // zero torque, walking
    service.set({}, true, milliseconds(0));
    loco.set(start_state, true);
    const std::string result = return_motion_service("ai", no_rival);
    CHECK(result.find("control returned to the motion service (ai), damping") == 0);
    CHECK(service.selected() == std::vector<std::string>{"ai"} && loco.requested() == damp);
  }

  // The motion service does not answer: fails, nothing selected, no Damp
  service.set({}, true, milliseconds(0), Answer::Never);
  loco.set(0, true);
  CHECK_REFUSED(return_motion_service("ai", no_rival), "motion service does not answer");
  CHECK(service.selected().empty() && loco.requested().empty());

  // Someone else activated a mode in the meantime: left as it is
  service.set({"normal"}, true, milliseconds(0));
  CHECK_REFUSED(return_motion_service("ai", no_rival), "a motion mode is already active (normal), left as it is");
  CHECK(service.selected().empty() && loco.requested().empty());

  // SelectMode does not take effect: fails after the wait, no Damp, no second selection
  service.set({}, true, milliseconds(0));
  service.selection_fails();
  CHECK_REFUSED(return_motion_service("ai", no_rival), "SelectMode(ai) returned 0, but CheckMode reports ''");
  CHECK(service.selected() == std::vector<std::string>{"ai"} && loco.requested().empty());

  // Damp does not take effect: fails after kServiceAttempts Damp, nothing else requested
  service.set({}, true, milliseconds(0));
  loco.set(500, false);
  CHECK_REFUSED(return_motion_service("ai", no_rival), "motion service ai is active, but damping is not confirmed after 3 Damp");
  CHECK(service.selected() == std::vector<std::string>{"ai"} &&
        loco.requested() == std::vector<int>(kServiceAttempts, kDampFsmId));

  // A foreign LowCmd before the selection: nothing selected
  service.set({}, true, milliseconds(0));
  loco.set(0, true);
  CHECK_REFUSED(return_motion_service("ai", [] { return true; }), "another LowCmd publisher appeared during the return");
  CHECK(service.selected().empty() && loco.requested().empty());

  // The selected service sends LowCmd again, as expected on the robot: not taken for another program, damping follows.
  // The rival test is the controller's: a foreign LowCmd since the last cycle.
  auto& observer = start_observer();
  std::this_thread::sleep_for(milliseconds(300));
  service.set({}, true, milliseconds(0));
  service.sends_lowcmd();
  loco.set(500, true);
  loco.on_set([] { std::this_thread::sleep_for(milliseconds(50)); });  // also during the Damp
  const std::int64_t foreign_before = observer.last_foreign_ns();
  const auto foreign_since = [&observer, foreign_before] { return observer.last_foreign_ns() != foreign_before; };
  CHECK(return_motion_service("ai", foreign_since).find("control returned to the motion service (ai), damping") == 0);
  CHECK(loco.requested() == damp && foreign_since());  // it did send during the return

  // Another program sends before the selection: nothing selected
  auto& other_program = start_other_program();
  service.set({}, true, milliseconds(0));
  loco.set(0, true);
  const std::int64_t quiet_before = observer.last_foreign_ns();
  other_program = true;
  std::this_thread::sleep_for(milliseconds(100));
  CHECK_REFUSED(return_motion_service("ai", [&observer, quiet_before] { return observer.last_foreign_ns() != quiet_before; }),
                "another LowCmd publisher appeared during the return");
  CHECK(service.selected().empty() && loco.requested().empty());
  other_program = false;

  // Someone changes the motion mode after the first Damp: detected, no second Damp, no success
  service.set({}, true, milliseconds(0));
  loco.set(500, false);
  loco.on_set([&service] { service.set({"normal"}, true, milliseconds(0)); });
  CHECK_REFUSED(return_motion_service("ai", no_rival), "the active motion mode changed to 'normal' during the return");
  CHECK(loco.requested() == damp);

  // The mode changes while the FSM is asked, and the answer is damping: no success for the old mode
  service.set({}, true, milliseconds(0));
  loco.set(0, true);
  loco.on_get([&service] { service.set({"normal"}, true, milliseconds(0)); });
  CHECK_REFUSED(return_motion_service("ai", no_rival), "the active motion mode changed to 'normal' during the return");
  CHECK(loco.requested() == damp);
  loco.set(0, true);

  // The locomotion service does not answer: the same failure, no other mode selected
  service.set({}, true, milliseconds(0));
  loco.set(0, true, false);
  CHECK_REFUSED(return_motion_service("ai", no_rival), "damping is not confirmed");
  CHECK(service.selected() == std::vector<std::string>{"ai"});
}

}  // namespace

int main(int argc, char** argv) {
  const std::string part = argc == 2 ? argv[1] : "";
  open_simulation_network();
  if (part == "release") release();
  else if (part == "return") give_back();
  else CHECK(false);
  std::printf("test_authority %s: %d checks, %d failures\n", part.c_str(), g_checks, g_failures);
  finish_process(g_failures == 0 ? 0 : 1);
}
