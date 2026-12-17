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

  explicit Bench(bool hw = false) : fsm(with_mode(hw)), hardware(hw) {}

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
    if (fsm.publishing()) {
      input = healthy();
      if (second) second(input);
      sent = fsm.may_publish(input);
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

void refused_arming(const Change& first, const std::string& reason) {
  Bench bench(true);
  bench.cycle([&](auto& i) { i.requests.arm = true; first(i); });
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
      const double q0 = config.default_joint_pos[i];
      CHECK_NEAR(bench.fsm.command(start, {}).q[i], 0.4, 1e-6);
      command = bench.fsm.command(start + 1500 * kMs, {});
      CHECK_NEAR(command.q[i], (0.4 + q0) / 2, 1e-6);
      CHECK(command.kp[i] == config.joint_stiffness[i] && command.kd[i] == config.joint_damping[i]);
      CHECK(command.dq[i] == 0 && command.tau[i] == 0);
      CHECK_NEAR(bench.fsm.command(start + 9000 * kMs, {}).q[i], q0, 1e-6);
    }
    for (int k = 0; k < 298; ++k) bench.cycle();
    bench.cycle([](auto& i) { i.requests.rl = true; });  // 2.99 s
    CHECK(bench.fsm.mode() == Mode::FixStand && bench.saw("FixStand not finished"));
    bench.cycle([](auto& i) { i.requests.rl = true; });  // 3.00 s
    CHECK(bench.fsm.mode() == Mode::RL);
    JointArray target{};
    target[5] = 7;  // far outside the joint range: passed on unchanged
    CHECK(bench.fsm.command(bench.now, target).q[5] == 7 && bench.fsm.command(bench.now, target).kp[5] == config.joint_stiffness[5]);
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
  fault_in_rl([](auto& i) { i.robot.reject_streak = 3; i.robot.last_reject = Reject::Crc; }, Mode::Passive, "LowState: invalid messages, crc");
  fault_in_rl([](auto& i) { i.robot.wrong_mode = true; }, Mode::Passive, "wrong mode_machine");
  fault_in_rl([](auto& i) { tip_over(i, 1.01); }, Mode::Passive, "bad orientation");
  fault_in_rl([](auto& i) { i.requests.stop = true; }, Mode::Passive, "user stop");
  fault_in_rl([](auto& i) { i.robot.stop_chord = true; }, Mode::Passive, "user stop");

  fault_in_rl([](auto& i) { i.authority.last_not_released_ns = 1; }, Mode::Silent, "motion service");  // over already

  // ---- The check before sending: authority, stop, age of the state
  held_back_in_rl([](auto& i) { i.last_foreign_ns = 1; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.authority.active_mode = "ai"; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.authority.answered = false; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.authority.checked_ns = i.now_ns - 1001 * kMs; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.authority.last_not_released_ns = 1; }, Mode::Silent);
  held_back_in_rl([](auto& i) { i.requests.stop = true; }, Mode::Passive);
  held_back_in_rl([](auto& i) { i.requests.exit = true; }, Mode::Passive);
  held_back_in_rl([](auto& i) { i.robot.stop_chord = true; }, Mode::Passive);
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
      bench.to_passive();
      bench.cycle(change, change);
      CHECK(bench.sent && bench.fsm.mode() == Mode::Passive);
    }
    for (const Change& change : {foreign, not_released}) {
      Bench bench(true);
      bench.to_passive();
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
      i.robot.reject_streak = 2;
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
    standing.to_passive();
    standing.cycle([&](auto& i) { lying(i); i.requests.fixstand = true; }, lying);
    CHECK((standing.fsm.mode() == Mode::FixStand) == !hardware);
    standing.cycle(lying, lying);
    CHECK((standing.fsm.mode() == Mode::FixStand) == !hardware);
  }

  // ---- The policy step: failed, or its command too old
  {
    Bench bench;
    bench.to_rl();
    bench.fsm.policy_fault("broken");
    CHECK(bench.fsm.mode() == Mode::Passive && bench.fsm.command(bench.now, {}).kd[0] == 3);
    bench.cycle();
    CHECK(bench.saw("RL -> Passive: policy fault: broken") && bench.fsm.mode() == Mode::Passive && bench.sent);
  }
  for (bool first_command : {true, false}) {  // one limit, also for the first command after the entry
    for (int age_ms : {11, 21, 30, 31}) {     // the state was 2 ms old at the start
      Bench bench;
      first_command ? bench.request_rl((age_ms - 2) * kMs) : bench.to_rl();
      if (!first_command) bench.cycle({}, {}, (age_ms - 2) * kMs);
      CHECK(bench.sent == (age_ms <= 30));  // a missed deadline of 10 ms alone holds nothing back
      CHECK(bench.fsm.mode() == (age_ms <= 30 ? Mode::RL : Mode::Passive));
      CHECK(bench.saw("policy fault: command older than 30 ms") == (age_ms == 31));
    }
  }

  // ---- Several faults at once: authority, exit, state, tilt, stop
  {
    const Change everything = [](auto& i) {
      i.last_foreign_ns = i.now_ns;
      i.requests.exit = i.requests.stop = true;
      i.robot.wrong_mode = true;
      tip_over(i, 2);
    };
    const auto without = [&](int removed) {
      return [=](FsmInput& i) {
        everything(i);
        if (removed >= 1) i.last_foreign_ns = 0;
        if (removed >= 2) i.requests.exit = false;
        if (removed >= 3) i.robot.wrong_mode = false;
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

  // ---- Arming
  refused_arming([](auto& i) { i.robot.received_ns = 0; }, "none received");
  refused_arming([](auto& i) { i.robot.received_ns = i.now_ns - 21 * kMs; }, "no valid message");
  refused_arming([](auto& i) { i.robot.wrong_mode = true; }, "wrong mode_machine");
  refused_arming([](auto& i) { i.robot.stop_chord = true; }, "stop is pressed");
  refused_arming([](auto& i) { i.authority = {}; }, "motion service not confirmed released");
  refused_arming([](auto& i) { i.authority.active_mode = "ai"; }, "motion service not confirmed released");
  {
    Bench bench;
    bench.cycle([](auto& i) { i.requests.arm = i.requests.stop = true; });
    CHECK(bench.fsm.mode() == Mode::Idle);  // stop wins
    const std::int64_t recent = bench.now + 10 * kMs - 499 * kMs;
    bench.cycle([=](auto& i) { i.requests.arm = true; i.last_foreign_ns = recent; });
    CHECK(bench.fsm.mode() == Mode::Idle && bench.saw("refused: arm: another LowCmd publisher"));
    const std::int64_t foreign = bench.now - 600 * kMs;  // quiet for longer than 0.5 s
    const Change old = [=](auto& i) { i.last_foreign_ns = foreign; };
    bench.cycle([=](auto& i) { old(i); i.requests.arm = true; }, old);
    CHECK(bench.fsm.mode() == Mode::Passive && bench.sent);
    bench.cycle([](auto& i) { i.last_foreign_ns = i.now_ns; });  // but a new one is a fault
    CHECK(bench.fsm.mode() == Mode::Silent);
  }
  {  // exit before anything was sent: ends without damping
    Bench bench;
    bench.cycle([](auto& i) { i.requests.exit = true; });
    CHECK(bench.fsm.finished() && !bench.fsm.publishing() && !bench.fsm.lost_authority());
  }
  {  // a foreign command right after the arming, before our first one: nothing is sent, the program ends
    Bench bench;
    const Change foreign = [](auto& i) { i.last_foreign_ns = 5; };
    bench.cycle([](auto& i) { i.requests.arm = true; }, foreign);
    CHECK(!bench.sent);
    bench.cycle(foreign);
    CHECK(bench.fsm.mode() == Mode::Silent && bench.fsm.lost_authority());
  }
  return test_result("test_fsm");
}
