// The state machine with artificial time: every transition, every fault, their priority, and the check before
// sending.
#include <cmath>
#include <functional>
#include <string>

#include "check.hpp"
#include "g1_23dof/config.hpp"
#include "g1_23dof/fsm.hpp"

using namespace g1;

namespace {

constexpr std::int64_t kTestMs = 1'000'000;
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
    input.robot.received_ns = now - 2 * kTestMs;
    input.robot.state.quaternion = {1, 0, 0, 0};
    if (hardware) input.authority = {now - 100 * kTestMs, true, ""};
    return input;
  }
  // One whole cycle: the update, then the command is sent unless the state machine has finished.
  void cycle(const Change& change = {}) {
    now += 10 * kTestMs;
    FsmInput input = healthy();
    if (change) change(input);
    fsm.update(input);
    sent = !fsm.finished();
    for (const auto& event : fsm.take_events()) events += event + "\n";
  }
  bool saw(const std::string& text) const { return events.find(text) != std::string::npos; }

  void to_fixstand() {
    cycle([](auto& i) { i.requests.fixstand = true; });
  }
  void request_rl() {  // the cycle of the entry is the last one
    to_fixstand();
    for (int k = 0; k < 300; ++k) cycle();
    cycle([](auto& i) { i.requests.rl = true; });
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
  bool sent = false;  // a command left in the last cycle
  std::int64_t now = 10'000 * kTestMs;
  std::string events;
};

using Change = Bench::Change;

// The fault ends RL in the cycle that reads it.
void fault_in_rl(const Change& fault, Mode expected, const std::string& reason) {
  Bench bench(true);
  bench.to_rl();
  bench.cycle(fault);
  CHECK(bench.fsm.mode() == expected);
  if (!bench.saw(reason)) std::printf("events: %s", bench.events.c_str());
  CHECK(bench.saw(reason));
  CHECK(bench.fsm.finished() == (expected == Mode::Terminated));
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
    for (std::int64_t delay : {std::int64_t{10 * kTestMs}, std::int64_t{3000 * kTestMs}}) {
      Bench bench(hardware);  // only for its healthy inputs
      Fsm fsm(with_mode(hardware));
      FsmInput input = bench.healthy();
      input.robot.state.q.fill(0.3F);
      fsm.start(input);
      CHECK(fsm.mode() == Mode::FixStand);
      const auto events = fsm.take_events();
      CHECK(events.size() == 1 && events[0] == "start checks passed, FixStand: moving to the default pose");
      input.now_ns += delay;
      input.robot.received_ns = input.now_ns - 2 * kTestMs;
      if (hardware) input.authority.checked_ns = input.now_ns - 100 * kTestMs;
      input.robot.state.q.fill(0.35F);  // the newest valid pose of the first cycle
      fsm.update(input);
      CHECK(fsm.mode() == Mode::FixStand);
      for (int i = 0; i < kJoints; ++i) {
        const double q0 = config.default_joint_pos[i];
        CHECK_NEAR(fsm.fixstand_target(input.now_ns)[i], 0.35, 1e-6);
        CHECK_NEAR(fsm.fixstand_target(input.now_ns + 1500 * kTestMs)[i], (0.35 + q0) / 2, 1e-6);
        CHECK_NEAR(fsm.fixstand_target(input.now_ns + 9000 * kTestMs)[i], q0, 1e-6);
      }
      input.now_ns += 10 * kTestMs;
      input.robot.state.q.fill(0.5F);
      fsm.update(input);  // later cycles keep the start pose
      CHECK_NEAR(fsm.fixstand_target(input.now_ns - 10 * kTestMs)[0], 0.35, 1e-6);
    }
  }
  // ---- The normal way
  {
    Bench bench;
    bench.cycle();
    CHECK(bench.fsm.mode() == Mode::FixStand && bench.sent && bench.saw("start checks passed, FixStand"));
    for (int k = 0; k < 1000; ++k) bench.cycle();  // 10 s: never RL by itself
    CHECK(bench.fsm.mode() == Mode::FixStand && bench.sent);
    bench.cycle([](auto& i) { i.robot.received_ns = i.now_ns - 21 * kTestMs; i.requests.rl = true; });  // a fault wins over RL
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("FixStand -> Passive: LowState: no valid message for 20 ms"));
    for (int k = 0; k < 100; ++k) bench.cycle();  // the end of the fault activates nothing
    CHECK(bench.fsm.mode() == Mode::Passive);

    bench.cycle([](auto& i) { i.requests.rl = true; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("RL: only from FixStand"));

    bench.cycle([](auto& i) { i.requests.fixstand = true; i.robot.state.q.fill(0.4F); });
    CHECK(bench.fsm.mode() == Mode::FixStand);
    const std::int64_t start = bench.now;
    for (int i = 0; i < kJoints; ++i) {  // straight line from the measured pose to the default pose, then held
      const double q0 = config.default_joint_pos[i];
      CHECK_NEAR(bench.fsm.fixstand_target(start)[i], 0.4, 1e-6);
      CHECK_NEAR(bench.fsm.fixstand_target(start + 1500 * kTestMs)[i], (0.4 + q0) / 2, 1e-6);
      CHECK_NEAR(bench.fsm.fixstand_target(start + 9000 * kTestMs)[i], q0, 1e-6);
    }
    bench.cycle([](auto& i) { i.requests.rl = true; });  // 10 ms after the entry: RL does not wait for the end of the ramp
    CHECK(bench.fsm.mode() == Mode::RL);
    bench.cycle();
    CHECK(bench.fsm.mode() == Mode::RL);

    bench.cycle([](auto& i) { i.requests.exit = true; i.requests.rl = true; i.requests.fixstand = true; });
    CHECK(bench.saw("exit requested: damping, then stop") && bench.saw("RL -> Passive: exit"));
    CHECK(bench.fsm.mode() == Mode::Passive);
    for (int k = 0; k < 199; ++k) bench.cycle([](auto& i) { i.requests.fixstand = true; i.robot.received_ns = 1; });
    CHECK(bench.fsm.mode() == Mode::Passive && !bench.fsm.finished());  // nothing interrupts the damping
    CHECK(bench.sent);
    bench.cycle();
    CHECK(bench.fsm.finished() && bench.fsm.mode() == Mode::Terminated && !bench.fsm.lost_authority());
    CHECK(bench.saw("exit sequence complete; publishing stopped"));
  }

  {  // exit wins over an activation that FixStand would accept
    Bench bench;
    bench.to_fixstand();
    bench.cycle([](auto& i) { i.requests.exit = true; i.requests.rl = true; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("FixStand -> Passive: exit"));
  }

  // ---- Faults in RL
  fault_in_rl([](auto& i) { i.last_foreign_ns = i.now_ns - kTestMs; }, Mode::Terminated, "another LowCmd publisher");
  fault_in_rl([](auto& i) { i.last_foreign_ns = 1; }, Mode::Terminated, "another LowCmd publisher");  // however old
  fault_in_rl([](auto& i) { i.authority.active_mode = "ai"; }, Mode::Terminated, "motion service");
  fault_in_rl([](auto& i) { i.authority.answered = false; }, Mode::Terminated, "motion service");
  fault_in_rl([](auto& i) { i.authority.checked_ns = i.now_ns - 1001 * kTestMs; }, Mode::Terminated, "motion service");
  fault_in_rl([](auto& i) { i.requests.exit = true; }, Mode::Passive, "RL -> Passive: exit");
  fault_in_rl([](auto& i) { i.robot.received_ns = i.now_ns - 21 * kTestMs; }, Mode::Passive, "LowState: no valid message for 20 ms");
  fault_in_rl([](auto& i) { i.robot.longest_gap_ns = 21 * kTestMs; }, Mode::Passive, "LowState: no valid message for 20 ms");

  fault_in_rl([](auto& i) { i.authority.last_not_released_ns = 1; }, Mode::Terminated, "motion service");  // over already

  // ---- Just inside the limits nothing happens
  {
    Bench bench(true);
    bench.to_rl();
    const Change inside = [](auto& i) {
      i.robot.received_ns = i.now_ns - 20 * kTestMs;
      i.robot.longest_gap_ns = 20 * kTestMs;
      i.authority.checked_ns = i.now_ns - 1000 * kTestMs;
    };
    bench.cycle(inside);
    CHECK(bench.fsm.mode() == Mode::RL && bench.events.empty() && bench.sent);
  }

  // ---- The policy step failed
  {
    Bench bench;
    bench.to_rl();
    bench.fsm.check_policy_fault("broken");
    CHECK(bench.fsm.mode() == Mode::Passive);
    bench.cycle();
    CHECK(bench.saw("RL -> Passive: policy fault: broken") && bench.fsm.mode() == Mode::Passive && bench.sent);
  }
  // ---- Several faults at once: authority, exit, state
  {
    const Change everything = [](auto& i) {
      i.last_foreign_ns = i.now_ns;
      i.requests.exit = true;
      i.robot.longest_gap_ns = 21 * kTestMs;
    };
    const auto without = [&](int removed) {
      return [=](FsmInput& i) {
        everything(i);
        if (removed >= 1) i.last_foreign_ns = 0;
        if (removed >= 2) i.requests.exit = false;
      };
    };
    const char* order[] = {"authority lost", "RL -> Passive: exit", "LowState: "};
    for (int removed = 0; removed < 3; ++removed) {
      Bench bench(true);
      bench.to_rl();
      bench.cycle(without(removed));
      CHECK(bench.saw(order[removed]));
    }
  }
  {  // authority lost during the exit damping: Terminated at once
    Bench bench;
    bench.to_rl();
    bench.cycle([](auto& i) { i.requests.exit = true; });
    bench.cycle([](auto& i) { i.last_foreign_ns = i.now_ns; });
    CHECK(bench.fsm.mode() == Mode::Terminated && bench.fsm.lost_authority());
  }

  // ---- FixStand and Passive: a stale state ends FixStand, and no FixStand starts from one
  {
    Bench bench(true);
    bench.to_fixstand();
    bench.cycle([](auto& i) { i.robot.received_ns = i.now_ns - 25 * kTestMs; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("FixStand -> Passive: LowState: no valid message for 20 ms"));
    CHECK(bench.sent);  // damping
    bench.cycle([](auto& i) { i.requests.fixstand = true; i.robot.received_ns = i.now_ns - 25 * kTestMs; });
    CHECK(bench.fsm.mode() == Mode::Passive);
  }

  // ---- Start checks
  refused_start([](auto& i) { i.robot.received_ns = 0; }, "LowState: none received");
  refused_start([](auto& i) { i.robot.received_ns = i.now_ns - 21 * kTestMs; }, "LowState: no valid message for 20 ms");
  refused_start([](auto& i) { i.robot.longest_gap_ns = 21 * kTestMs; }, "LowState: no valid message for 20 ms");
  refused_start([](auto& i) { i.requests.exit = true; }, "exit requested");
  refused_start([](auto& i) { i.authority = {}; }, "motion service not confirmed released");
  refused_start([](auto& i) { i.authority.active_mode = "ai"; }, "motion service not confirmed released");
  refused_start([](auto& i) { i.authority.checked_ns = i.now_ns - 1001 * kTestMs; }, "motion service not confirmed released");
  refused_start([](auto& i) { i.last_foreign_ns = i.now_ns - 499 * kTestMs; }, "another LowCmd publisher");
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
      input.last_foreign_ns = input.now_ns - 500 * kTestMs;
      input.authority.last_not_released_ns = input.now_ns - 900 * kTestMs;
      fsm.start(input);
      fsm.update(input);
      CHECK(fsm.mode() == Mode::FixStand);
      (foreign ? input.last_foreign_ns : input.authority.last_not_released_ns) = input.now_ns;
      fsm.update(input);
      CHECK(fsm.mode() == Mode::Terminated && fsm.lost_authority() && fsm.finished());
    }
  }
  return test_result("test_fsm");
}
