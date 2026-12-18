// The state machine with artificial time: every transition, every fault, their priority, and the check before
// sending.
#include <cmath>
#include <functional>
#include <string>

#include "check.hpp"
#include "config.hpp"
#include "fsm.hpp"

using namespace g1;

namespace {

constexpr std::int64_t kMs = 1'000'000;
const Config config = load_config(SOURCE_DIR "/config/g1_23dof.yaml");

Config with_mode(bool hardware) {
  Config changed = config;
  changed.hardware = hardware;
  return changed;
}

// Drives a state machine with healthy inputs, 10 ms per cycle. `change` modifies the inputs of one read.
struct Bench {
  using Change = std::function<void(FsmInput&)>;

  explicit Bench(bool hw = false) : fsm(with_mode(hw)), hardware(hw) { fsm.start(healthy()); }

  FsmInput healthy() const {
    FsmInput input;
    input.now_ns = now;
    input.robot.received_ns = now - 2 * kMs;
    input.robot.state.quaternion = {1, 0, 0, 0};
    if (hardware) input.authority = {now - 100 * kMs, true, ""};
    return input;
  }
  // One whole cycle: update, `work` (policy step), check before sending. `second` changes the inputs of that check.
  // An event that the check finds is still there in the next cycle, as with the real readers.
  void cycle(const Change& first = {}, const Change& second = {}, std::int64_t work = kMs) {
    now += 10 * kMs;
    FsmInput input = healthy();
    if (first) first(input);
    fsm.update(input);
    now += work;
    sent = false;
    if (!fsm.finished()) {
      input = healthy();
      if (second) second(input);
      sent = fsm.may_publish(input);
    }
    now -= work;
    for (const auto& event : fsm.take_events()) events += event + "\n";
  }
  bool saw(const std::string& text) const { return events.find(text) != std::string::npos; }

  void to_fixstand() {
    cycle([](auto& i) { i.requests.fixstand = true; });
  }
  void request_rl(std::int64_t work = kMs) {  // the cycle of the entry is the last one
    to_fixstand();
    for (int k = 0; k < 300; ++k) cycle();
    cycle([](auto& i) { i.requests.rl = true; }, {}, work);
  }
  void to_rl() {
    request_rl();
    CHECK(fsm.mode() == Mode::RL);
    cycle();
    CHECK(fsm.mode() == Mode::RL && sent);
    events.clear();
  }

  Fsm fsm;
  bool hardware;
  bool sent = false;  // the command of the last cycle was allowed to leave
  std::int64_t now = 10'000 * kMs;
  std::string events;
};

using Change = Bench::Change;

void tip_over(FsmInput& input, double angle) {
  input.robot.state.quaternion = {static_cast<float>(std::cos(angle / 2)), static_cast<float>(std::sin(angle / 2)), 0, 0};
}

// The fault ends RL in the cycle that reads it.
void fault_in_rl(const Change& fault, Mode expected, const std::string& reason) {
  Bench bench(true);
  bench.to_rl();
  bench.cycle(fault);
  CHECK(bench.fsm.mode() == expected);
  if (!bench.saw(reason)) std::printf("events: %s", bench.events.c_str());
  CHECK(bench.saw(reason));
  CHECK(bench.fsm.finished() == (expected == Mode::Silent));
}

// It appears during the policy step: the command is held back, and the next cycle reacts.
void held_back_in_rl(const Change& fault, Mode expected) {
  Bench bench(true);
  bench.to_rl();
  bench.cycle({}, fault);
  CHECK(!bench.sent && bench.fsm.mode() == Mode::RL && bench.events.empty());
  bench.cycle(fault);
  CHECK(bench.fsm.mode() == expected);
}

// The program cannot begin to send. The checks before the release of the motion service (check_start without it)
// refuse the same, except a motion service that is not released yet and a foreign LowCmd, which may be its own.
void refused_start(const Change& change, const std::string& reason) {
  Bench bench(true);  // only for its healthy inputs
  Fsm fsm(with_mode(true));
  FsmInput input = bench.healthy();
  fsm.start(input);  // these are accepted
  change(input);
  Fsm refused(with_mode(true));
  CHECK_REFUSED(refused.start(input), "start refused, nothing was sent: " + reason);
  CHECK(refused.take_events().empty());
  if (reason == "motion service not confirmed released" || reason == "another LowCmd publisher") {
    refused.check_start(input, false);  // must not throw
  } else {
    CHECK_REFUSED(refused.check_start(input, false), "start refused, nothing was sent: " + reason);
  }
  CHECK(refused.take_events().empty() && refused.mode() == Mode::Passive);  // check_start changes nothing
}

}  // namespace

int main() {
  // ---- The start: FixStand, the same straight line as from Passive. It begins in the first cycle, from the pose read
  // there, also if that cycle comes late
  for (bool hardware : {false, true}) {
    for (std::int64_t delay : {std::int64_t{10 * kMs}, std::int64_t{3000 * kMs}}) {
      Bench bench(hardware);  // only for its healthy inputs
      Fsm fsm(with_mode(hardware));
      FsmInput input = bench.healthy();
      input.robot.state.q.fill(0.3F);
      fsm.start(input);
      CHECK(fsm.mode() == Mode::FixStand);
      const auto events = fsm.take_events();
      CHECK(events.size() == 1 && events[0] == "start checks passed, FixStand: moving to the default pose");
      input.now_ns += delay;
      input.robot.received_ns = input.now_ns - 2 * kMs;
      if (hardware) input.authority.checked_ns = input.now_ns - 100 * kMs;
      input.robot.state.q.fill(0.35F);  // the newest valid pose of the first cycle
      fsm.update(input);
      CHECK(fsm.mode() == Mode::FixStand && fsm.may_publish(input));
      for (int i = 0; i < kJoints; ++i) {
        const double q0 = config.default_joint_pos[i];
        CHECK_NEAR(fsm.fixstand_target(input.now_ns)[i], 0.35, 1e-6);
        CHECK_NEAR(fsm.fixstand_target(input.now_ns + 1500 * kMs)[i], (0.35 + q0) / 2, 1e-6);
        CHECK_NEAR(fsm.fixstand_target(input.now_ns + 9000 * kMs)[i], q0, 1e-6);
      }
      input.now_ns += 10 * kMs;
      input.robot.state.q.fill(0.5F);
      fsm.update(input);  // later cycles keep the start pose
      CHECK_NEAR(fsm.fixstand_target(input.now_ns - 10 * kMs)[0], 0.35, 1e-6);
    }
  }
  for (bool hardware : {false, true}) {  // lying robot: the entry condition of FixStand holds at the start too
    Bench bench(hardware);
    Fsm fsm(with_mode(hardware));
    FsmInput input = bench.healthy();
    tip_over(input, 1.6);
    fsm.start(input);
    CHECK(fsm.mode() == (hardware ? Mode::Passive : Mode::FixStand));
    const auto events = fsm.take_events();
    CHECK(events.size() == 1 && (events[0].find("FixStand refused: bad orientation") != std::string::npos) == hardware);
  }

  // ---- The normal way
  {
    Bench bench;
    bench.cycle();
    CHECK(bench.fsm.mode() == Mode::FixStand && bench.sent && bench.saw("start checks passed, FixStand"));
    for (int k = 0; k < 1000; ++k) bench.cycle();  // 10 s: never RL by itself
    CHECK(bench.fsm.mode() == Mode::FixStand && bench.sent);
    bench.cycle([](auto& i) { i.requests.stop = true; i.requests.rl = true; });  // stop wins over RL
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("FixStand -> Passive: user stop"));
    for (int k = 0; k < 100; ++k) bench.cycle();  // releasing the stop activates nothing
    CHECK(bench.fsm.mode() == Mode::Passive);

    bench.cycle([](auto& i) { i.requests.rl = true; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("RL: only from FixStand"));

    bench.cycle([](auto& i) { i.requests.fixstand = true; i.robot.state.q.fill(0.4F); });
    CHECK(bench.fsm.mode() == Mode::FixStand);
    const std::int64_t start = bench.now;
    for (int i = 0; i < kJoints; ++i) {  // straight line from the measured pose to the default pose, then held
      const double q0 = config.default_joint_pos[i];
      CHECK_NEAR(bench.fsm.fixstand_target(start)[i], 0.4, 1e-6);
      CHECK_NEAR(bench.fsm.fixstand_target(start + 1500 * kMs)[i], (0.4 + q0) / 2, 1e-6);
      CHECK_NEAR(bench.fsm.fixstand_target(start + 9000 * kMs)[i], q0, 1e-6);
    }
    bench.cycle([](auto& i) { i.requests.rl = true; });  // 10 ms after the entry: RL does not wait for the end of the ramp
    CHECK(bench.fsm.mode() == Mode::RL);
    bench.cycle();
    CHECK(bench.fsm.mode() == Mode::RL);

    bench.cycle([](auto& i) { i.requests.stop = true; i.requests.rl = true; i.requests.fixstand = true; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("RL -> Passive: user stop"));
    bench.cycle([](auto& i) { i.requests.exit = true; });
    CHECK(bench.saw("exit requested: damping, then stop") && bench.fsm.mode() == Mode::Passive);
    for (int k = 0; k < 199; ++k) bench.cycle([](auto& i) { i.requests.fixstand = true; i.robot.received_ns = 1; });
    CHECK(bench.fsm.mode() == Mode::Passive && !bench.fsm.finished());  // nothing interrupts the damping
    CHECK(bench.sent);
    bench.cycle();
    CHECK(bench.fsm.finished() && bench.fsm.mode() == Mode::Silent && !bench.fsm.lost_authority());
    CHECK(bench.saw("exit sequence complete; publishing stopped"));
  }

  // ---- Faults in RL
  fault_in_rl([](auto& i) { i.last_foreign_ns = i.now_ns - kMs; }, Mode::Silent, "another LowCmd publisher");
  fault_in_rl([](auto& i) { i.last_foreign_ns = 1; }, Mode::Silent, "another LowCmd publisher");  // however old
  fault_in_rl([](auto& i) { i.authority.active_mode = "ai"; }, Mode::Silent, "motion service");
  fault_in_rl([](auto& i) { i.authority.answered = false; }, Mode::Silent, "motion service");
  fault_in_rl([](auto& i) { i.authority.checked_ns = i.now_ns - 1001 * kMs; }, Mode::Silent, "motion service");
  fault_in_rl([](auto& i) { i.requests.exit = true; }, Mode::Passive, "RL -> Passive: exit");
  fault_in_rl([](auto& i) { i.robot.received_ns = i.now_ns - 21 * kMs; }, Mode::Passive, "LowState: no valid message for 20 ms");
  fault_in_rl([](auto& i) { i.robot.longest_gap_ns = 21 * kMs; }, Mode::Passive, "LowState: no valid message for 20 ms");
  fault_in_rl([](auto& i) { tip_over(i, 1.01); }, Mode::Passive, "bad orientation");
  fault_in_rl([](auto& i) { i.requests.stop = true; }, Mode::Passive, "user stop");

  fault_in_rl([](auto& i) { i.authority.last_not_released_ns = 1; }, Mode::Silent, "motion service");  // over already

  // ---- The check before sending: authority, stop, age of the state
  held_back_in_rl([](auto& i) { i.last_foreign_ns = 1; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.authority.active_mode = "ai"; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.authority.answered = false; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.authority.checked_ns = i.now_ns - 1001 * kMs; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.authority.last_not_released_ns = 1; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.requests.stop = true; }, Mode::Passive);
  held_back_in_rl([](auto& i) { i.requests.exit = true; }, Mode::Passive);
  held_back_in_rl([](auto& i) { i.robot.received_ns = i.now_ns - 21 * kMs; }, Mode::Passive);
  {  // the same for FixStand; damping is held back only without authority
    const Change stop = [](auto& i) { i.requests.stop = true; };
    const Change no_state = [](auto& i) { i.robot.received_ns = i.now_ns - 500 * kMs; };
    const Change foreign = [](auto& i) { i.last_foreign_ns = i.now_ns; };
    const Change not_released = [](auto& i) { i.authority.active_mode = "ai"; };
    for (const Change& change : {stop, no_state, foreign, not_released}) {
      Bench bench(true);
      bench.to_fixstand();
      CHECK(bench.sent);
      bench.cycle({}, change);
      CHECK(!bench.sent && bench.fsm.mode() == Mode::FixStand);
    }
    for (const Change& change : {stop, no_state}) {
      Bench bench(true);
      bench.cycle(change, change);
      CHECK(bench.sent && bench.fsm.mode() == Mode::Passive);
    }
    for (const Change& change : {foreign, not_released}) {
      Bench bench(true);
      bench.cycle({}, change);
      CHECK(!bench.sent);
      bench.cycle(change);
      CHECK(bench.fsm.mode() == Mode::Silent && !bench.sent);
    }
  }

  // ---- Just inside the limits nothing happens
  {
    Bench bench(true);
    bench.to_rl();
    const Change inside = [](auto& i) {
      i.robot.received_ns = i.now_ns - 20 * kMs;
      i.robot.longest_gap_ns = 20 * kMs;
      i.authority.checked_ns = i.now_ns - 1000 * kMs;
      tip_over(i, 0.99);
    };
    bench.cycle(inside, inside);
    CHECK(bench.fsm.mode() == Mode::RL && bench.events.empty() && bench.sent);
  }

  // ---- Tilt: a limit of the hardware mode. Simulation has none, in FixStand, at its entry and in RL
  for (bool hardware : {false, true}) {
    const Change lying = [](auto& i) { tip_over(i, 1.6); };
    Bench bench(hardware);
    bench.to_rl();
    bench.cycle(lying, lying);
    CHECK((bench.fsm.mode() == Mode::RL && bench.sent) == !hardware);
    CHECK(bench.saw("bad orientation") == hardware);
    Bench standing(hardware);
    standing.cycle([&](auto& i) { lying(i); i.requests.fixstand = true; }, lying);
    CHECK((standing.fsm.mode() == Mode::FixStand) == !hardware);
    standing.cycle(lying, lying);
    CHECK((standing.fsm.mode() == Mode::FixStand) == !hardware);
  }

  // ---- The policy step: failed, or slow
  {
    Bench bench;
    bench.to_rl();
    bench.fsm.policy_fault("broken");
    CHECK(bench.fsm.mode() == Mode::Passive);
    bench.cycle();
    CHECK(bench.saw("RL -> Passive: policy fault: broken") && bench.fsm.mode() == Mode::Passive && bench.sent);
  }
  for (bool first_command : {true, false}) {  // a slow step alone holds nothing back: only the newest state counts
    for (int work_ms : {11, 31, 100}) {
      Bench bench;
      first_command ? bench.request_rl(work_ms * kMs) : bench.to_rl();
      if (!first_command) bench.cycle({}, {}, work_ms * kMs);
      CHECK(bench.sent && bench.fsm.mode() == Mode::RL && bench.events.find("policy fault") == std::string::npos);
    }
  }

  // ---- Several faults at once: authority, exit, state, tilt, stop
  {
    const Change everything = [](auto& i) {
      i.last_foreign_ns = i.now_ns;
      i.requests.exit = i.requests.stop = true;
      i.robot.longest_gap_ns = 21 * kMs;
      tip_over(i, 2);
    };
    const auto without = [&](int removed) {
      return [=](FsmInput& i) {
        everything(i);
        if (removed >= 1) i.last_foreign_ns = 0;
        if (removed >= 2) i.requests.exit = false;
        if (removed >= 3) i.robot.longest_gap_ns = 0;
        if (removed >= 4) tip_over(i, 0);
      };
    };
    const char* order[] = {"authority lost", "RL -> Passive: exit", "LowState: ", "bad orientation", "user stop"};
    for (int removed = 0; removed < 5; ++removed) {
      Bench bench(true);
      bench.to_rl();
      bench.cycle(without(removed));
      CHECK(bench.saw(order[removed]));
    }
  }
  {  // authority lost during the exit damping: silent at once
    Bench bench;
    bench.to_rl();
    bench.cycle([](auto& i) { i.requests.exit = true; });
    bench.cycle([](auto& i) { i.last_foreign_ns = i.now_ns; });
    CHECK(bench.fsm.mode() == Mode::Silent && bench.fsm.lost_authority());
  }

  // ---- FixStand and Passive
  {
    Bench bench(true);
    bench.to_fixstand();
    bench.cycle([](auto& i) { tip_over(i, 1.01); });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("FixStand -> Passive: bad orientation"));
    bench.cycle([](auto& i) { tip_over(i, 3.1); });
    CHECK(bench.fsm.mode() == Mode::Passive);  // damping stays possible in any orientation
    bench.cycle([](auto& i) { i.requests.fixstand = true; tip_over(i, 1.01); });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("refused: FixStand: bad orientation"));
    bench.cycle([](auto& i) { i.requests.fixstand = true; i.robot.received_ns = i.now_ns - 25 * kMs; });
    CHECK(bench.fsm.mode() == Mode::Passive);
  }

  // ---- Start checks
  refused_start([](auto& i) { i.robot.received_ns = 0; }, "LowState: none received");
  refused_start([](auto& i) { i.robot.received_ns = i.now_ns - 21 * kMs; }, "LowState: no valid message for 20 ms");
  refused_start([](auto& i) { i.robot.longest_gap_ns = 21 * kMs; }, "LowState: no valid message for 20 ms");
  refused_start([](auto& i) { i.requests.stop = true; }, "stop is pressed");
  refused_start([](auto& i) { i.requests.exit = true; }, "exit requested");
  refused_start([](auto& i) { i.authority = {}; }, "motion service not confirmed released");
  refused_start([](auto& i) { i.authority.active_mode = "ai"; }, "motion service not confirmed released");
  refused_start([](auto& i) { i.authority.checked_ns = i.now_ns - 1001 * kMs; }, "motion service not confirmed released");
  refused_start([](auto& i) { i.last_foreign_ns = i.now_ns - 499 * kMs; }, "another LowCmd publisher");
  refused_start([](auto& i) { i.last_foreign_ns = i.now_ns; }, "another LowCmd publisher");
  {  // before the release: the motion service's own LowCmd stream, with the service still active, does not stop it
    Bench bench(true);
    Fsm fsm(with_mode(true));
    FsmInput input = bench.healthy();
    input.last_foreign_ns = input.now_ns;
    input.authority.active_mode = "ai";
    fsm.check_start(input, false);  // must not throw
    CHECK_REFUSED(fsm.check_start(input, true), "motion service not confirmed released");
    input.authority.active_mode.clear();
    CHECK_REFUSED(fsm.check_start(input, true), "another LowCmd publisher");  // released, but LowCmd goes on
    input.last_foreign_ns = input.now_ns - kForeignQuietNs;
    fsm.start(input);  // it has stopped
    CHECK(fsm.mode() == Mode::FixStand);
  }
  {  // events that were over in time are only remembered; a new one after the start is a loss of authority
    for (bool foreign : {true, false}) {
      Bench bench(true);
      Fsm fsm(with_mode(true));
      FsmInput input = bench.healthy();
      input.last_foreign_ns = input.now_ns - 500 * kMs;
      input.authority.last_not_released_ns = input.now_ns - 900 * kMs;
      fsm.start(input);
      fsm.update(input);
      CHECK(fsm.mode() == Mode::FixStand && fsm.may_publish(input));
      (foreign ? input.last_foreign_ns : input.authority.last_not_released_ns) = input.now_ns;
      CHECK(!fsm.may_publish(input));  // also before the very first command
      fsm.update(input);
      CHECK(fsm.mode() == Mode::Silent && fsm.lost_authority() && fsm.finished());
    }
  }
  return test_result("test_fsm");
}
