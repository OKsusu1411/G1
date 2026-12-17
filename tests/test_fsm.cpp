// The state machine with artificial time: every transition, every fault, their priority, and the second check.
#include <cmath>
#include <functional>
#include <string>

#include "check.hpp"
#include "config.hpp"
#include "fsm.hpp"

using namespace g1;

namespace {

constexpr std::int64_t kMs = 1'000'000;
const Config config = Config::load(SOURCE_DIR "/config/g1_23dof.yaml");

// Drives a state machine with healthy inputs, 10 ms per cycle. `change` modifies the inputs of one read.
struct Bench {
  using Change = std::function<void(FsmInput&)>;

  explicit Bench(bool hw = false, bool direct = false) : fsm(config, hw, direct), hardware(hw) {}

  FsmInput healthy() const {
    FsmInput input;
    input.now_ns = now;
    input.robot.received_ns = now - 2 * kMs;
    input.robot.state.quaternion = {1, 0, 0, 0};
    if (hardware) input.authority = {now - 100 * kMs, true, ""};
    return input;
  }
  // One whole cycle: first decision, `work` (policy step), second decision.
  void cycle(const Change& first = {}, const Change& second = {}, std::int64_t work = kMs) {
    now += 10 * kMs;
    FsmInput input = healthy();
    if (first) first(input);
    fsm.update(input);
    now += work;
    if (fsm.publishing()) {
      input = healthy();
      if (second) second(input);
      fsm.recheck(input);
    }
    now -= work;
    for (const auto& event : fsm.take_events()) events += event + "\n";
  }
  bool saw(const std::string& text) const { return events.find(text) != std::string::npos; }

  void to_passive() { cycle([](auto& i) { i.requests.arm = true; }); }
  void to_fixstand() {
    to_passive();
    cycle([](auto& i) { i.requests.fixstand = true; });
  }
  void to_rl() {
    to_fixstand();
    for (int k = 0; k < 300; ++k) cycle();
    cycle([](auto& i) { i.requests.rl = true; });
    CHECK(fsm.mode() == Mode::RL);
    fsm.command_sent();
    cycle();
    CHECK(fsm.mode() == Mode::RL && !fsm.entered_rl());
    events.clear();
  }

  Fsm fsm;
  bool hardware;
  std::int64_t now = 10'000 * kMs;
  std::string events;
};

using Change = Bench::Change;

void tip_over(FsmInput& input, double angle) {
  input.robot.state.quaternion = {static_cast<float>(std::cos(angle / 2)), static_cast<float>(std::sin(angle / 2)), 0, 0};
}

// The fault ends RL, whichever of the two reads sees it.
void fault_in_rl(const Change& fault, Mode expected, const std::string& reason) {
  for (bool in_second_read : {false, true}) {
    Bench bench(true);
    bench.to_rl();
    in_second_read ? bench.cycle({}, fault) : bench.cycle(fault);
    CHECK(bench.fsm.mode() == expected);
    if (!bench.saw(reason)) std::printf("events: %s", bench.events.c_str());
    CHECK(bench.saw(reason));
    CHECK(bench.fsm.finished() == (expected == Mode::Silent));
  }
}

void refused_arming(const Change& first, const Change& second, const std::string& reason) {
  Bench bench(true);
  bench.cycle([&](auto& i) { i.requests.arm = true; if (first) first(i); }, second);
  CHECK(bench.fsm.mode() == Mode::Idle && !bench.fsm.publishing());
  if (!bench.saw(reason)) std::printf("events: %s", bench.events.c_str());
  CHECK(bench.saw(reason));
  bench.to_passive();  // a later attempt works
  CHECK(bench.fsm.mode() == Mode::Passive);
}

}  // namespace

int main() {
  // ---- The normal way
  {
    Bench bench;
    bench.cycle();
    CHECK(bench.fsm.mode() == Mode::Idle && !bench.fsm.publishing());
    bench.cycle([](auto& i) { i.requests.rl = true; });
    CHECK(bench.fsm.mode() == Mode::Idle && bench.saw("refused: arm first"));
    bench.to_passive();
    CHECK(bench.saw("IDLE -> Passive: armed") && bench.fsm.publishing());
    JointCommand command = bench.fsm.command(bench.now, {});
    for (int i = 0; i < kJoints; ++i) CHECK(command.kp[i] == 0 && command.kd[i] == 3 && command.tau[i] == 0);

    bench.cycle([](auto& i) { i.requests.rl = true; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("only from a finished FixStand"));

    bench.cycle([](auto& i) { i.requests.fixstand = true; i.robot.state.q.fill(0.4F); });
    CHECK(bench.fsm.mode() == Mode::FixStand);
    const std::int64_t start = bench.now;
    for (int i = 0; i < kJoints; ++i) {  // straight line from the measured pose to the default pose, training gains
      const double q0 = config.joints[i].q_default;
      CHECK_NEAR(bench.fsm.command(start, {}).q[i], 0.4, 1e-6);
      command = bench.fsm.command(start + 1500 * kMs, {});
      CHECK_NEAR(command.q[i], (0.4 + q0) / 2, 1e-6);
      CHECK(command.kp[i] == static_cast<float>(config.joints[i].kp) && command.kd[i] == static_cast<float>(config.joints[i].kd));
      CHECK(command.dq[i] == 0 && command.tau[i] == 0);
      CHECK_NEAR(bench.fsm.command(start + 9000 * kMs, {}).q[i], q0, 1e-6);
    }
    for (int k = 0; k < 298; ++k) bench.cycle();
    bench.cycle([](auto& i) { i.requests.rl = true; });  // 2.99 s
    CHECK(bench.fsm.mode() == Mode::FixStand && bench.saw("FixStand not finished"));
    bench.cycle([](auto& i) { i.requests.rl = true; });  // 3.00 s
    CHECK(bench.fsm.mode() == Mode::RL && bench.fsm.entered_rl() && bench.fsm.rl_entries() == 1);
    JointArray target{};
    target[5] = 7;  // far outside the joint range: passed on unchanged
    CHECK(bench.fsm.command(bench.now, target).q[5] == 7 && bench.fsm.command(bench.now, target).kp[5] == static_cast<float>(config.joints[5].kp));
    bench.cycle();
    CHECK(bench.fsm.mode() == Mode::RL && !bench.fsm.entered_rl());  // the policy is reset once per entry

    bench.cycle([](auto& i) { i.requests.stop = true; i.requests.rl = true; i.requests.fixstand = true; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("RL -> Passive: user stop"));
    bench.cycle([](auto& i) { i.requests.exit = true; });
    CHECK(bench.saw("exit requested: damping, then stop") && bench.fsm.mode() == Mode::Passive);
    const std::int64_t end = bench.now + 2000 * kMs;
    for (int k = 0; k < 199; ++k) bench.cycle([](auto& i) { i.requests.fixstand = true; i.robot.received_ns = 1; });
    CHECK(bench.fsm.mode() == Mode::Passive && !bench.fsm.finished());  // nothing interrupts the damping
    CHECK(bench.fsm.decision_expires_ns() == end);  // no damping after the two seconds
    bench.cycle();
    CHECK(bench.fsm.finished() && bench.fsm.mode() == Mode::Silent && !bench.fsm.lost_authority());
    CHECK(bench.saw("exit sequence complete; publishing stopped"));
  }

  // ---- Faults in RL, found by the first or the second read
  fault_in_rl([](auto& i) { i.last_foreign_ns = i.now_ns - kMs; }, Mode::Silent, "another LowCmd publisher");
  fault_in_rl([](auto& i) { i.last_foreign_ns = 1; }, Mode::Silent, "another LowCmd publisher");  // however old
  fault_in_rl([](auto& i) { i.authority.active_mode = "ai"; }, Mode::Silent, "motion service");
  fault_in_rl([](auto& i) { i.authority.answered = false; }, Mode::Silent, "motion service");
  fault_in_rl([](auto& i) { i.authority.checked_ns = i.now_ns - 1001 * kMs; }, Mode::Silent, "motion service");
  fault_in_rl([](auto& i) { i.requests.exit = true; }, Mode::Passive, "RL -> Passive: exit");
  fault_in_rl([](auto& i) { i.robot.received_ns = i.now_ns - 21 * kMs; }, Mode::Passive, "invalid or stale LowState (last one is 21.0 ms old)");
  fault_in_rl([](auto& i) { i.robot.longest_gap_ns = 21 * kMs; }, Mode::Passive, "gap of 21.0 ms");
  fault_in_rl([](auto& i) { i.robot.reject_streak = 3; }, Mode::Passive, "3 rejected");
  fault_in_rl([](auto& i) { i.robot.wrong_mode = true; i.robot.last_reject = Reject::ModeMachine; }, Mode::Passive, "mode_machine is not 10");
  fault_in_rl([](auto& i) { tip_over(i, 1.01); }, Mode::Passive, "bad orientation");
  fault_in_rl([](auto& i) { i.requests.stop = true; }, Mode::Passive, "user stop");
  fault_in_rl([](auto& i) { i.robot.stop_chord = true; }, Mode::Passive, "user stop");

  fault_in_rl([](auto& i) { i.authority.last_not_released_ns = 1; }, Mode::Silent, "motion service");  // over already

  // ---- Just inside the limits nothing happens
  {
    Bench bench(true);
    bench.to_rl();
    const Change inside = [](auto& i) {
      i.robot.received_ns = i.now_ns - 20 * kMs;
      i.robot.longest_gap_ns = 20 * kMs;
      i.robot.reject_streak = 2;
      i.authority.checked_ns = i.now_ns - 1000 * kMs;
      tip_over(i, 0.99);
    };
    bench.cycle(inside, inside);
    CHECK(bench.fsm.mode() == Mode::RL && bench.events.empty());
  }

  // ---- The result of the policy step: failed, too old, too late after the entry
  {
    Bench bench;
    bench.to_rl();
    bench.cycle({}, [](auto& i) { i.policy_error = "broken"; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.saw("policy error: broken"));
  }
  for (int age_ms : {29, 31}) {  // the state was 2 ms old at the start
    Bench bench;
    bench.to_rl();
    bench.cycle({}, {}, (age_ms - 2) * kMs);
    CHECK((bench.fsm.mode() == Mode::RL) == (age_ms == 29));
    CHECK(bench.saw("stale policy target") == (age_ms == 31));
  }
  for (int work_ms : {19, 21}) {
    Bench bench(false, true);
    bench.cycle([](auto& i) { i.requests.arm = true; }, {}, work_ms * kMs);
    CHECK((bench.fsm.mode() == Mode::RL) == (work_ms == 19));
    CHECK(bench.saw("first policy target too late") == (work_ms == 21));
    CHECK(work_ms == 19 || (!bench.saw("IDLE ->") && bench.fsm.rl_entries() == 0));
    CHECK(work_ms == 19 || bench.fsm.mode() == Mode::Idle);  // nothing had been sent yet
  }
  for (bool first_write_fails : {false, true}) {  // the limit of 20 ms holds until a command has really left
    Bench bench(false, true);
    bench.cycle([](auto& i) { i.requests.arm = true; });
    if (!first_write_fails) bench.fsm.command_sent();
    bench.cycle();
    CHECK(bench.fsm.mode() == Mode::RL);
    bench.cycle();  // 21 ms after the entry
    CHECK((bench.fsm.mode() == Mode::RL) == !first_write_fails);
  }
  {
    Bench bench;
    bench.to_rl();
    bench.cycle();
    // until when the second check (1 ms later, state received 1 ms before the first) is valid
    const std::int64_t received = bench.now + kMs - 2 * kMs;
    CHECK(bench.fsm.decision_expires_ns() == received + 20 * kMs);
    bench.cycle({}, {}, 25 * kMs);  // the target is computed from a state received at now - 2 ms
    CHECK(bench.fsm.mode() == Mode::RL && bench.fsm.decision_expires_ns() == bench.now - 2 * kMs + 30 * kMs);
    bench.cycle({}, [](auto& i) { i.requests.stop = true; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.fsm.decision_expires_ns() == kNeverExpires);
  }
  {
    Bench bench(true);
    bench.to_rl();
    const auto old_answer = [](auto& i) { i.authority.checked_ns = i.now_ns - 995 * kMs; };
    bench.cycle(old_answer, old_answer);
    CHECK(bench.fsm.decision_expires_ns() == bench.now + kMs + 5 * kMs);
    bench.cycle(old_answer, [&](auto& i) { old_answer(i); i.requests.stop = true; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.fsm.decision_expires_ns() == bench.now + kMs + 5 * kMs);
  }

  // ---- Several faults at once: authority, exit, state, policy, tilt, stop
  {
    const Change everything = [](auto& i) {
      i.last_foreign_ns = i.now_ns;
      i.requests.exit = i.requests.stop = true;
      i.robot.wrong_mode = true;
      i.policy_error = "broken";
      tip_over(i, 2);
    };
    const auto without = [&](int removed) {
      return [=](FsmInput& i) {
        everything(i);
        if (removed >= 1) i.last_foreign_ns = 0;
        if (removed >= 2) i.requests.exit = false;
        if (removed >= 3) i.robot.wrong_mode = false;
        if (removed >= 4) i.policy_error.clear();
        if (removed >= 5) tip_over(i, 0);
      };
    };
    const char* order[] = {"authority lost", "RL -> Passive: exit", "invalid or stale LowState", "policy error", "bad orientation", "user stop"};
    for (int removed = 0; removed < 6; ++removed) {
      Bench bench;
      bench.to_rl();
      bench.cycle({}, without(removed));
      CHECK(bench.saw(order[removed]));
    }
  }
  {  // an exit found by the second read ends the damping at the same time as any other
    Bench bench;
    bench.to_rl();
    bench.cycle({}, [](auto& i) { i.requests.exit = true; });
    CHECK(bench.fsm.mode() == Mode::Passive && bench.fsm.decision_expires_ns() == bench.now + kMs + 2000 * kMs);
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
    Bench bench;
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

  // ---- Arming
  refused_arming([](auto& i) { i.robot.received_ns = 0; }, {}, "none received");
  refused_arming([](auto& i) { i.robot.received_ns = i.now_ns - 21 * kMs; }, {}, "no valid LowState");
  refused_arming([](auto& i) { i.robot.wrong_mode = true; i.robot.last_reject = Reject::ModeMachine; }, {}, "mode_machine is not 10");
  refused_arming([](auto& i) { i.robot.stop_chord = true; }, {}, "stop is pressed");
  refused_arming([](auto& i) { i.authority = {}; }, {}, "motion service not confirmed released");
  refused_arming([](auto& i) { i.authority.active_mode = "ai"; }, {}, "motion service not confirmed released");
  // ... and a fault that appears between the two reads takes the arming back before anything is sent
  refused_arming({}, [](auto& i) { i.requests.stop = true; }, "refused: arm: user stop");
  refused_arming({}, [](auto& i) { i.robot.wrong_mode = true; }, "refused: arm: invalid");
  refused_arming({}, [](auto& i) { i.authority.answered = false; }, "refused: arm: motion service");
  {
    Bench bench;
    bench.cycle([](auto& i) { i.requests.arm = i.requests.stop = true; });
    CHECK(bench.fsm.mode() == Mode::Idle);  // stop wins
    bench.cycle([](auto& i) { i.requests.arm = true; i.last_foreign_ns = i.now_ns - 499 * kMs; });
    CHECK(bench.fsm.mode() == Mode::Idle && bench.saw("refused: arm: another LowCmd publisher"));
    const std::int64_t foreign = bench.now - 600 * kMs;  // quiet for longer than 0.5 s
    const Change old = [=](auto& i) { i.last_foreign_ns = foreign; };
    bench.cycle([=](auto& i) { old(i); i.requests.arm = true; }, old);
    CHECK(bench.fsm.mode() == Mode::Passive);
    bench.cycle(old, [](auto& i) { i.last_foreign_ns = i.now_ns; });  // but a new one is a fault
    CHECK(bench.fsm.mode() == Mode::Silent);
  }
  for (bool in_second_read : {false, true}) {  // exit before anything was sent: ends without damping
    Bench bench;
    const Change exit = [](auto& i) { i.requests.exit = true; };
    in_second_read ? bench.cycle([](auto& i) { i.requests.arm = true; }, exit) : bench.cycle(exit);
    CHECK(bench.fsm.finished() && !bench.fsm.publishing() && !bench.fsm.lost_authority());
  }

  {  // exit and another fault at the same time while arming
    Bench bench;
    bench.cycle([](auto& i) { i.requests.arm = true; }, [](auto& i) { i.requests.exit = true; i.last_foreign_ns = i.now_ns; });
    CHECK(bench.fsm.finished() && bench.fsm.mode() == Mode::Idle);
  }

  // ---- Arming directly into RL: simulation only
  CHECK_REFUSED(Fsm(config, true, true), "simulation only");
  {
    Bench bench(false, true);
    bench.cycle([](auto& i) { i.requests.arm = true; tip_over(i, 1.01); });
    CHECK(bench.fsm.mode() == Mode::Idle);
    bench.to_passive();
    CHECK(bench.fsm.mode() == Mode::RL && bench.saw("IDLE -> RL: armed (entry rl)"));
  }
  return test_result("test_fsm");
}
