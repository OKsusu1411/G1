// The whole control loop against a fake robot, over real DDS on domain 1 / lo. One scenario per start:
//   test_loopback normal|start_checks|policy_faults|state_faults|foreign_command|gamepad|stop_during_inference|blocked_terminal|blocked_pipe
// The fake robot sends LowState with a gamepad packet at 500 Hz and records every LowCmd. The inference is a function of the test.
//   test_loopback timing   (not in ctest, about 80 s): the same with the real policy (OnnxRunner), FixStand 10 s and
//   RL 60 s; prints LowCmd intervals and inference times. Simulation only, like every scenario here.
#include <fcntl.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "check.hpp"
#include "command_publisher.hpp"
#include "config.hpp"
#include "controller.hpp"
#include "policy.hpp"
#include "robot_message.hpp"

using namespace g1;

namespace {

void wait_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

struct Received {
  std::int64_t time_ns;
  LowCmdMsg message;
  bool policy() const { return message.motor_cmd()[kLeftElbow].q() > 5; }
  bool damping() const { return message.motor_cmd()[0].kp() == 0 && message.motor_cmd()[0].kd() == 3; }
  static constexpr std::size_t kLeftElbow = 18;
};

// Everything here has callbacks of the SDK: never destroyed.
struct World {
  std::mutex mutex;
  std::vector<Received> commands;
  std::array<std::uint8_t, 40> gamepad{};  // what the fake robot sends
  std::atomic<bool> robot_on{true}, corrupt{false};  // corrupt: every message with a wrong CRC
  std::atomic<bool> mixed{false};  // a message with a wrong CRC 1 ms after every valid one
  std::atomic<float> joint_q{0.2F};  // every joint of the fake robot [rad]
  std::atomic<std::uint8_t> mode_machine{kRobotModeMachine};  // what the fake robot reports
  std::atomic<int> inference_ms{0}, inferences{0};
  std::atomic<int> inference_fault{0};  // 1 throw, 2 NaN
  std::atomic<std::int64_t> first_fault_ns{0};  // start of the first failing inference; 0 = none yet
  std::atomic<bool> inferring{false};
  std::atomic<float> vx{0}, wz{0};     // velocity command in the newest observation
  std::atomic<int> episode_starts{0};  // observations as after a reset: empty history
  OnnxRunner* onnx = nullptr;          // timing: the real policy instead of the test's function
  std::vector<std::pair<std::int64_t, double>> inferences_ms;  // timing: start [ns] and duration of each inference
  unitree::robot::ChannelPublisher<LowStateMsg> state{kLowStateTopic};
  unitree::robot::ChannelPublisher<LowCmdMsg> foreign{kLowCmdTopic};
  unitree::robot::ChannelSubscriber<LowCmdMsg> monitor{kLowCmdTopic};
  Config config = load_config(SOURCE_DIR "/config/g1_23dof.yaml");
  std::atomic<Controller*> controller{nullptr};  // the newest one; a test also uses it from a second thread
  std::thread robot, loop;
  std::atomic<bool> loop_ended{false};

  World() {
    config.hardware = false;  // whatever the file says
    open_simulation_network();
    state.InitChannel();
    foreign.InitChannel();
    monitor.InitChannel([this](const void* message) {
      const std::lock_guard<std::mutex> lock(mutex);
      commands.push_back({now_ns(), *static_cast<const LowCmdMsg*>(message)});
    });
    robot = std::thread([this] {
      auto next = std::chrono::steady_clock::now();
      for (std::uint32_t tick = 1;; ++tick) {
        JointArray q;
        q.fill(joint_q);
        LowStateMsg message = robot_message(tick, q);
        {
          const std::lock_guard<std::mutex> lock(mutex);
          message.wireless_remote() = gamepad;
        }
        message.mode_machine(mode_machine);
        seal(message);
        if (corrupt) message.crc(message.crc() ^ 1U);
        if (robot_on) state.Write(message);
        if (mixed) {
          std::this_thread::sleep_until(next + std::chrono::milliseconds(1));
          message.crc(message.crc() ^ 1U);
          state.Write(message);
        }
        std::this_thread::sleep_until(next += std::chrono::milliseconds(2));
      }
    });
  }

  // Empty = started. Otherwise the reason of the refusal; then the control loop does not run, as in main().
  std::string start() {
    controller = new Controller(config, [this](const std::vector<float>& o) { return infer(o); });
    const std::size_t before = own_count();
    std::string refusal;
    try {
      controller.load()->start();
    } catch (const std::runtime_error& error) {
      refusal = error.what();
    }
    CHECK(own_count() == before);  // not one command during the start checks
    if (refusal.empty()) {
      loop = std::thread([this] {
        controller.load()->run();
        loop_ended = true;
      });
      wait_ms(100);
    }
    return refusal;
  }
  std::size_t own_count() {  // commands of the controller: they always have damping, the foreign ones of the tests none
    const std::lock_guard<std::mutex> lock(mutex);
    return static_cast<std::size_t>(std::count_if(commands.begin(), commands.end(), [](const auto& c) { return c.message.motor_cmd()[0].kd() > 0; }));
  }

  void hold(std::initializer_list<Button> buttons, float left_y = 0, float right_x = 0) {
    const std::lock_guard<std::mutex> lock(mutex);
    gamepad = gamepad_packet(buttons, left_y, right_x);
  }
  void press(std::initializer_list<Button> buttons, int ms = 40) {
    hold(buttons);
    wait_ms(ms);
    hold({});
  }

  // Marks the left elbow with a target that no other mode produces.
  Action infer(const std::vector<float>& observation) {
    ++inferences;
    if (onnx != nullptr) {
      const std::int64_t start = now_ns();
      const Action action = onnx->run(observation);
      const std::lock_guard<std::mutex> lock(mutex);
      inferences_ms.emplace_back(start, static_cast<double>(now_ns() - start) * 1e-6);
      return action;
    }
    const bool empty = std::all_of(observation.begin() + 44, observation.begin() + 264, [](float v) { return v == 0; });
    episode_starts += empty ? 1 : 0;
    vx = observation[6];  // see policy.hpp
    wz = observation[8];
    inferring = true;
    wait_ms(inference_ms);
    inferring = false;
    if (inference_fault != 0 && first_fault_ns == 0) first_fault_ns = now_ns();
    if (inference_fault == 1) throw std::runtime_error("test failure");
    Action action{};
    action[7] = 20;  // left elbow in policy order: target 1.309 + 0.5 * 20
    if (inference_fault == 2) action[0] = NAN;
    return action;
  }

  std::size_t count() {
    const std::lock_guard<std::mutex> lock(mutex);
    return commands.size();
  }
  std::vector<Received> since(std::size_t start) {
    const std::lock_guard<std::mutex> lock(mutex);
    return {commands.begin() + static_cast<std::ptrdiff_t>(start), commands.end()};
  }
  Received last() {
    const std::lock_guard<std::mutex> lock(mutex);
    return commands.back();
  }
  void to_rl() {
    press({Button::L2, Button::Up});
    wait_ms(3100);
    press({Button::R1, Button::X});
    wait_ms(200);
    CHECK(last().policy());
  }
  // After a fault: damping, and the policy does not come back by itself.
  void expect_damping() {
    wait_ms(300);
    const int before = inferences;
    const std::size_t start = count();
    wait_ms(200);
    CHECK(count() - start >= 15);
    for (const auto& command : since(start)) CHECK(command.damping());
    CHECK(inferences == before);
  }
  void exit() {
    press({Button::Select});
    for (int i = 0; i < 300 && !loop_ended; ++i) wait_ms(10);
    CHECK(loop_ended);
    CHECK(controller.load()->return_control() == "simulation: no control to return");  // a normal end
  }
};

void normal(World& world) {
  wait_ms(200);
  // Without any button: FixStand from the newest pose (main() changed it from 0.2 to -0.1 rad during the start checks),
  // training gains
  const LowCmdMsg first = world.since(0).front().message;
  for (int i = 0; i < kJoints; ++i) {
    const auto& motor = first.motor_cmd()[static_cast<std::size_t>(kJointSlots[i])];
    CHECK(std::fabs(motor.q() + 0.1F) <= 0.02F && motor.kp() == world.config.joint_stiffness[i] &&
          motor.kd() == world.config.joint_damping[i]);
  }
  const std::size_t start = world.count();
  wait_ms(1000);
  CHECK_NEAR(world.count() - start, 100, 3);  // 100 Hz on the wire
  wait_ms(1900);
  CHECK(world.inferences == 0 && !world.last().policy());  // never RL by itself
  const LowCmdMsg stand = world.last().message;  // FixStand at the default pose after 3 s
  CHECK(stand.crc() == message_crc(stand));
  for (int i = 0; i < kJoints; ++i) {
    const auto& motor = stand.motor_cmd()[static_cast<std::size_t>(kJointSlots[i])];
    CHECK(motor.q() == world.config.default_joint_pos[i] && motor.kp() == world.config.joint_stiffness[i] &&
          motor.kd() == world.config.joint_damping[i]);
  }
  world.press({Button::R1, Button::X});
  wait_ms(200);
  CHECK(world.last().policy());
  wait_ms(1000);
  CHECK_NEAR(world.inferences, 120, 4);  // one inference per cycle

  const LowCmdMsg command = world.last().message;
  CHECK(command.crc() == message_crc(command) && command.mode_machine() == kRobotModeMachine);  // the robot's, back
  CHECK_NEAR(command.motor_cmd()[Received::kLeftElbow].q(), world.config.default_joint_pos[16] + 10, 1e-5);
  CHECK_NEAR(command.motor_cmd()[25].q(), world.config.default_joint_pos[21], 1e-6);  // right elbow
  CHECK(command.motor_cmd()[0].kp() == world.config.joint_stiffness[0]);

  world.mode_machine = 9;  // another reported value goes back from the next command on, in RL and in damping
  wait_ms(50);
  CHECK(world.last().message.mode_machine() == 9 && world.last().policy());
  world.press({Button::L2, Button::F1, Button::B});
  world.expect_damping();
  CHECK(world.last().message.mode_machine() == 9);
  world.mode_machine = kRobotModeMachine;
  CHECK(world.episode_starts == 1);
  world.to_rl();  // a second episode works, and starts with a reset
  CHECK(world.episode_starts == 2);
  const std::int64_t exit_start = now_ns();
  world.exit();
  wait_ms(50);
  CHECK(world.last().damping());
  CHECK_NEAR(static_cast<double>(world.last().time_ns - exit_start) * 1e-9, 2.0, 0.05);  // damping for 2 s, then silence
  CHECK(!world.controller.load()->lost_authority());
}

// Every reason to refuse the start, on the wire: no command at all. Afterwards a start works.
void start_checks(World& world) {
  const auto refused = [&](const std::string& reason) {
    const std::string refusal = world.start();
    if (refusal.find(reason) == std::string::npos) std::printf("refusal: '%s'\n", refusal.c_str());
    CHECK(refusal.find("start refused, nothing was sent") == 0 && refusal.find(reason) != std::string::npos);
    wait_ms(200);
    CHECK(world.own_count() == 0);
  };
  world.robot_on = false;
  refused("LowState: none received");
  world.robot_on = true;
  world.corrupt = true;  // every message is rejected, so none is received
  refused("LowState: none received");
  world.corrupt = false;
  world.hold({Button::L2, Button::F1, Button::B});
  refused("stop is pressed");
  world.hold({Button::Select});
  refused("exit requested");
  world.hold({});
  const auto refused_after_short_press = [&](std::initializer_list<Button> buttons, const std::string& reason) {
    std::thread early([&] {  // over long before the checks end
      wait_ms(1000);
      world.press(buttons);
    });
    refused(reason);
    early.join();
  };
  refused_after_short_press({Button::L2, Button::F1, Button::B}, "stop is pressed");
  refused_after_short_press({Button::Select}, "exit requested");
  std::thread signal([&] {
    wait_ms(1000);
    world.controller.load()->request_exit();  // Ctrl-C while the checks are running
  });
  refused("exit requested");
  signal.join();
  CHECK(world.count() == 0);

  std::atomic<bool> sending{true};
  std::thread foreign([&] {
    while (sending) {
      world.foreign.Write(position_command(kRobotModeMachine, {}, {}, {}));  // not a command the controller sends itself
      wait_ms(50);
    }
  });
  refused("another LowCmd publisher");
  sending = false;
  foreign.join();

  world.hold({Button::L2, Button::Up});  // held during the checks: the start is the same
  CHECK(world.start().empty());
  wait_ms(200);
  CHECK(world.own_count() >= 25 && !world.last().damping() && !world.last().policy());  // FixStand
  world.exit();
}

void policy_faults(World& world) {
  world.to_rl();
  for (int fault : {1, 2}) {
    const std::size_t start = world.count();
    world.first_fault_ns = 0;
    world.inference_fault = fault;
    world.expect_damping();
    // The failing cycle itself sends damping: not its zero or NaN target, not the last RL target, and not nothing (the
    // next cycle would come 10 ms later). Assumes that the previous command, published about 10 ms before the failing
    // inference, has arrived by then, like the other time limits of these tests.
    const auto after = world.since(start);
    const auto first = std::find_if(after.begin(), after.end(), [&](const auto& c) { return c.time_ns > world.first_fault_ns; });
    CHECK(world.first_fault_ns != 0 && first != after.end() && first->damping());
    CHECK(first != after.end() && first->time_ns - world.first_fault_ns < 5'000'000);
    for (const auto& command : after) CHECK(command.policy() || command.damping());
    world.inference_fault = 0;
    world.to_rl();
  }
  // An inference of 15 ms: every deadline is missed, but the targets are fresh enough and are sent
  world.inference_ms = 15;
  std::size_t start = world.count();
  wait_ms(500);
  CHECK(world.last().policy());
  CHECK_NEAR(world.count() - start, 33, 4);
  // Back to normal: the 17 lost cycles are not made up for
  start = world.count();
  world.inference_ms = 0;
  wait_ms(200);
  CHECK_NEAR(world.count() - start, 20, 2);
  // 40 ms: the target of every inference is still sent, because the newest robot state is fresh. There is no limit
  // on the age of the state from which an RL command was computed.
  world.inference_ms = 40;
  wait_ms(50);
  start = world.count();
  wait_ms(500);
  const auto slow = world.since(start);
  CHECK_NEAR(slow.size(), 12, 3);
  for (const auto& command : slow) CHECK(command.policy());
  world.inference_ms = 0;
  world.exit();
}

void state_faults(World& world) {
  world.to_rl();
  world.robot_on = false;
  const std::int64_t lost = now_ns();
  wait_ms(200);
  world.robot_on = true;
  world.expect_damping();
  for (const auto& command : world.since(0)) {
    if (!command.policy()) continue;
    CHECK(command.time_ns - lost < 35'000'000);  // at most 20 ms + one cycle + margin of the test
  }
  // Rejected messages between valid ones (250 in 0.5 s) are only dropped: RL goes on
  world.to_rl();
  std::size_t start = world.count();
  world.mixed = true;
  wait_ms(500);
  world.mixed = false;
  const auto mixed = world.since(start);
  CHECK(mixed.size() >= 45);
  for (const auto& command : mixed) CHECK(command.policy());
  // Only rejected messages: RL goes on until the last valid state is older than 20 ms, then Passive.
  // An immediate reaction to the first rejected message would end RL within about 2 ms.
  start = world.count();
  world.corrupt = true;
  const std::int64_t wrong = now_ns();
  wait_ms(200);
  world.corrupt = false;
  world.expect_damping();
  std::int64_t last_policy = 0;
  for (const auto& command : world.since(start)) {
    if (command.policy()) last_policy = command.time_ns - wrong;
  }
  if (!(last_policy > 6'000'000 && last_policy < 35'000'000)) std::printf("last RL command %lld ns after the switch\n", static_cast<long long>(last_policy));
  CHECK(last_policy > 6'000'000 && last_policy < 35'000'000);
  world.exit();
}

void foreign_command(World& world) {
  world.to_rl();
  const std::int64_t sent = now_ns();
  world.foreign.Write(position_command(kRobotModeMachine, {}, {}, {}));
  wait_ms(300);
  CHECK(world.loop_ended && world.controller.load()->lost_authority());
  CHECK(world.last().time_ns - sent < 15'000'000);  // silent within a cycle
  CHECK(world.controller.load()->return_control() == "control not returned: authority was lost");
}

// Count, mean, 99th percentile and largest value [ms]; the 0.5 s after a change of mode are left out.
struct Stats {
  std::size_t count = 0;
  double mean = 0, p99 = 0, max = 0;
};
Stats stats(std::vector<double> values) {
  Stats s;
  s.count = values.size();
  if (values.empty()) return s;
  std::sort(values.begin(), values.end());
  for (double v : values) s.mean += v / static_cast<double>(values.size());
  s.p99 = values[static_cast<std::size_t>(std::ceil(0.99 * static_cast<double>(values.size()))) - 1];
  s.max = values.back();
  return s;
}
void print(const char* what, const Stats& s) {
  std::printf("%-32s %6zu samples, mean %6.2f ms, p99 %6.2f ms, max %6.2f ms\n", what, s.count, s.mean, s.p99, s.max);
}

void timing(World& world) {
  constexpr std::int64_t kSettleNs = 500'000'000;
  const std::int64_t fixstand_start = now_ns();
  wait_ms(10000);
  world.press({Button::R1, Button::X});
  const std::int64_t rl_start = now_ns();
  wait_ms(60000);
  const std::int64_t rl_end = now_ns();
  const auto intervals = [&world](std::int64_t from, std::int64_t to) {  // between commands of the controller
    std::vector<double> values;
    std::int64_t previous = 0;
    for (const auto& command : world.since(0)) {
      if (command.message.motor_cmd()[0].kd() <= 0 || command.time_ns < from || command.time_ns >= to) continue;
      if (previous != 0) values.push_back(static_cast<double>(command.time_ns - previous) * 1e-6);
      previous = command.time_ns;
    }
    return values;
  };
  std::vector<double> inference;
  double first_inference = 0;
  {
    const std::lock_guard<std::mutex> lock(world.mutex);
    if (!world.inferences_ms.empty()) first_inference = world.inferences_ms.front().second;
    for (const auto& [start, ms] : world.inferences_ms) {
      if (start >= rl_start + kSettleNs && start < rl_end) inference.push_back(ms);
    }
  }
  const Stats fixstand = stats(intervals(fixstand_start + kSettleNs, rl_start));
  const Stats rl = stats(intervals(rl_start + kSettleNs, rl_end));
  std::printf("LowCmd intervals at the fake robot (loopback, not the robot's network; limit p99 11 ms):\n");
  print("  FixStand", fixstand);
  print("  RL", rl);
  std::printf("inference (OnnxRunner::run), first one %.2f ms:\n", first_inference);
  print("  RL", stats(inference));
  std::printf("the controller's counters follow below (checked: deadline misses at most 0.1 %% of the cycles, write errors 0)\n");
  CHECK(fixstand.count > 900 && rl.count > 5900 && inference.size() > 5900);  // FixStand 9.5 s, RL 59.5 s at 100 Hz
  CHECK(fixstand.p99 <= 11 && rl.p99 <= 11);
  world.exit();
  unsigned long long cycles = 0, misses = 0, write_errors = 0;  // the controller has its counters only as text
  CHECK(std::sscanf(world.controller.load()->report().c_str(), "cycles %llu, deadline misses %llu, write errors %llu",
                    &cycles, &misses, &write_errors) == 3);
  CHECK(cycles > 6000 && misses * 1000 <= cycles && write_errors == 0);
}

void stop_during_inference(World& world) {
  world.to_rl();
  world.inference_ms = 8;
  wait_ms(100);
  for (int i = 0; i < 2000 && !world.inferring; ++i) std::this_thread::sleep_for(std::chrono::microseconds(100));
  wait_ms(1);
  const std::size_t start = world.count();
  world.hold({Button::L2, Button::Up, Button::F1, Button::B});  // an activation together with the stop must not act after it
  wait_ms(100);
  for (const auto& command : world.since(start)) CHECK(command.damping());  // not even the target being computed
  world.expect_damping();

  // the same with a stop that is over, after 4 ms, before the control loop looks at the gamepad again
  world.inference_ms = 0;
  world.hold({});
  wait_ms(50);
  world.to_rl();
  world.inference_ms = 8;
  wait_ms(100);
  for (int i = 0; i < 2000 && !world.inferring; ++i) std::this_thread::sleep_for(std::chrono::microseconds(100));
  world.press({Button::L2, Button::F1, Button::B}, 4);
  wait_ms(50);
  world.expect_damping();
  world.exit();
}

// Sticks and buttons on their way through LowState, and what is left of them when the gamepad is gone.
void gamepad(World& world) {
  const auto expect_velocity = [&](double vx, double wz) {
    wait_ms(50);
    CHECK_NEAR(world.vx, vx, 1e-6);
    CHECK_NEAR(world.wz, wz, 1e-6);
  };
  // the old stop chord L2 + B does nothing; the emergency stop button (L2 + F1 + B) stops
  wait_ms(100);
  world.hold({Button::L2, Button::B});
  wait_ms(100);
  CHECK(!world.last().damping());
  world.press({Button::L2, Button::F1, Button::B});
  world.expect_damping();
  // a chord acts once: what is still held after a stop does not activate again
  world.hold({Button::L2, Button::Up});
  wait_ms(100);
  CHECK(!world.last().damping());
  world.hold({Button::L2, Button::Up, Button::F1, Button::B});
  wait_ms(100);
  CHECK(world.last().damping());
  world.hold({Button::L2, Button::Up});
  wait_ms(100);
  CHECK(world.last().damping());
  world.press({});

  world.to_rl();
  expect_velocity(0, 0);
  world.hold({}, 0.5F, -0.25F);  // half forward, a quarter to the left
  expect_velocity(0.75, 0.25);
  world.hold({}, -1, 1);
  expect_velocity(0, -1);
  world.hold({}, 1, 0);
  expect_velocity(1.5, 0);

  // Gamepad lost, the robot sends a packet of zeros: the velocity goes to zero, the policy goes on
  world.hold({});
  expect_velocity(0, 0);
  CHECK(world.last().policy());

  // Gamepad lost, the robot repeats the last packet: this looks like a stick that is held still, so the velocity stays.
  // A known limit (docs/hardware.md). What still works is the end by signal, with damping.
  world.hold({}, 0.5F, 0);
  wait_ms(1000);
  expect_velocity(0.75, 0);
  CHECK(world.last().policy());
  CHECK_REFUSED(world.controller.load()->return_control(), "return_control() while commands are still sent");
  world.controller.load()->request_exit();  // Ctrl-C: the same normal end as Select
  wait_ms(50);
  CHECK(world.last().damping());
  for (int i = 0; i < 300 && !world.loop_ended; ++i) wait_ms(10);
  CHECK(world.loop_ended);
  CHECK(world.controller.load()->return_control() == "simulation: no control to return");
}

// Nobody reads the output (a stalled SSH connection): the loop goes on, only its messages are lost.
// Standard output is a full terminal or pipe from before the first message until the end.
void blocked_output(World& world) {
  const std::size_t start = world.count();
  for (int i = 0; i < 5; ++i) {
    world.press({Button::R1, Button::X}, 50);  // refused in Passive; each prints a line
    wait_ms(50);
  }
  CHECK_NEAR(world.count() - start, 50, 3);
  world.to_rl();
  world.press({Button::L2, Button::F1, Button::B});
  world.expect_damping();
  world.exit();
}

int block_output(bool terminal) {  // returns the original standard output
  const int original = dup(STDOUT_FILENO);
  int ends[2];
  if (terminal) {
    ends[0] = posix_openpt(O_RDWR | O_NOCTTY);
    grantpt(ends[0]);
    unlockpt(ends[0]);
    ends[1] = open(ptsname(ends[0]), O_WRONLY | O_NOCTTY);
  } else {
    CHECK(pipe(ends) == 0);
  }
  const int filler = open(("/proc/self/fd/" + std::to_string(ends[1])).c_str(), O_WRONLY | O_NOCTTY | O_NONBLOCK);
  const std::string text(100, 'x');
  for (int lost = 0; lost < 3;) lost += write(filler, text.data(), text.size()) <= 0 ? 1 : 0;
  dup2(ends[1], STDOUT_FILENO);
  return original;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string name = argc == 2 ? argv[1] : "";
  const bool blocked = name == "blocked_terminal" || name == "blocked_pipe";
  const int original_output = blocked ? block_output(name == "blocked_terminal") : STDOUT_FILENO;
  auto& world = *new World;
  if (name == "timing") world.onnx = new OnnxRunner(world.config);
  std::thread pose_change;  // normal: another pose after the first look of the start checks (1.5 s) and before the end
  if (name == "normal") pose_change = std::thread([&world] { wait_ms(1700); world.joint_q = -0.1F; });
  if (name != "start_checks") CHECK(world.start().empty());
  if (pose_change.joinable()) pose_change.join();
  if (name == "normal") normal(world);
  else if (name == "start_checks") start_checks(world);
  else if (name == "policy_faults") policy_faults(world);
  else if (name == "state_faults") state_faults(world);
  else if (name == "foreign_command") foreign_command(world);
  else if (name == "gamepad") gamepad(world);
  else if (name == "stop_during_inference") stop_during_inference(world);
  else if (blocked) blocked_output(world);
  else if (name == "timing") timing(world);
  else CHECK(false);
  dup2(original_output, STDOUT_FILENO);
  if (world.loop_ended) std::printf("%s", world.controller.load()->report().c_str());
  std::printf("test_loopback %s: %d checks, %d failures\n", name.c_str(), g_checks, g_failures);
  finish_process(g_failures == 0 ? 0 : 1);
}
