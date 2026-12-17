// The whole control loop against a fake robot, over real DDS on domain 1 / lo. One scenario per start:
//   test_loopback normal|policy_faults|state_faults|foreign_command|stop_during_inference|direct_rl
// The fake robot sends LowState at 500 Hz and records every LowCmd. The inference is a function of the test.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "check.hpp"
#include "command_publisher.hpp"
#include "config.hpp"
#include "controller.hpp"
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
  std::atomic<bool> robot_on{true};
  std::atomic<int> inference_ms{0}, inferences{0};
  std::atomic<int> inference_fault{0};  // 1 throw, 2 NaN
  std::atomic<bool> inferring{false}, stop_chord{false};
  std::atomic<int> episode_starts{0};  // observations as after a reset: empty history
  unitree::robot::ChannelPublisher<LowStateMsg> state{kLowStateTopic};
  unitree::robot::ChannelPublisher<LowCmdMsg> foreign{kLowCmdTopic};
  unitree::robot::ChannelSubscriber<LowCmdMsg> monitor{kLowCmdTopic};
  Config config = Config::load(SOURCE_DIR "/config/g1_23dof.yaml");
  OperatorInput input{config.policy, "0,0,0"};
  Controller* controller = nullptr;
  std::thread robot, loop;
  std::atomic<bool> loop_ended{false};

  explicit World(bool arm_into_rl) {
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
        LowStateMsg message = robot_message(tick);
        if (stop_chord) message.wireless_remote()[2] = 0x20;  // L2
        if (stop_chord) message.wireless_remote()[3] = 0x02;  // B
        seal(message);
        if (robot_on) state.Write(message);
        std::this_thread::sleep_until(next += std::chrono::milliseconds(2));
      }
    });
    ControllerOptions options;
    options.arm_into_rl = arm_into_rl;
    controller = new Controller(config, options, [this](const std::vector<float>& o) { return infer(o); }, input);
    controller->start();
    loop = std::thread([this] {
      controller->run();
      loop_ended = true;
    });
    wait_ms(700);
    CHECK(count() == 0);  // nothing is sent in Idle
  }

  // Marks the left elbow with a target that no other mode produces.
  Action infer(const std::vector<float>& observation) {
    ++inferences;
    const bool empty = std::all_of(observation.begin() + 44, observation.begin() + 264, [](float v) { return v == 0; });
    episode_starts += empty ? 1 : 0;
    inferring = true;
    wait_ms(inference_ms);
    inferring = false;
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
    if (count() == 0) {
      input.handle_key('a');
      wait_ms(100);
    }
    input.handle_key('f');
    wait_ms(3100);
    input.handle_key('r');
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
    input.handle_key('q');
    for (int i = 0; i < 300 && !loop_ended; ++i) wait_ms(10);
    CHECK(loop_ended);
  }
};

void normal(World& world) {
  world.input.handle_key('a');
  wait_ms(200);
  CHECK(world.last().damping());
  const std::size_t start = world.count();
  wait_ms(1000);
  CHECK_NEAR(world.count() - start, 100, 3);  // 100 Hz on the wire
  world.to_rl();
  wait_ms(1000);
  CHECK_NEAR(world.inferences, 120, 4);  // one inference per cycle

  const LowCmdMsg command = world.last().message;
  CHECK(command.crc() == message_crc(command) && command.mode_machine() == 10);
  CHECK_NEAR(command.motor_cmd()[Received::kLeftElbow].q(), world.config.joints[16].q_default + 10, 1e-5);
  CHECK_NEAR(command.motor_cmd()[25].q(), world.config.joints[21].q_default, 1e-6);  // right elbow
  CHECK(command.motor_cmd()[0].kp() == static_cast<float>(world.config.joints[0].kp));

  world.input.handle_key(' ');
  world.expect_damping();
  CHECK(world.episode_starts == 1);
  world.to_rl();  // a second episode works, and starts with a reset
  CHECK(world.episode_starts == 2);
  const std::int64_t exit_start = now_ns();
  world.exit();
  wait_ms(50);
  CHECK(world.last().damping());
  CHECK_NEAR(static_cast<double>(world.last().time_ns - exit_start) * 1e-9, 2.0, 0.05);  // damping for 2 s, then silence
  CHECK(!world.controller->lost_authority());
}

void policy_faults(World& world) {
  world.to_rl();
  for (int fault : {1, 2}) {
    world.inference_fault = fault;
    world.expect_damping();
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
  // 40 ms: nothing is sent meanwhile, and the old target is never sent
  world.inference_ms = 40;
  wait_ms(30);
  start = world.count();
  world.expect_damping();
  const auto commands = world.since(start);
  for (const auto& command : commands) CHECK(command.damping());
  // 25 ms at the entry: the first target is too late
  world.inference_ms = 25;
  world.input.handle_key('f');
  wait_ms(3100);
  start = world.count();
  world.input.handle_key('r');
  wait_ms(200);
  for (const auto& command : world.since(start)) CHECK(!command.policy());
  world.expect_damping();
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
  // one single message of another machine type
  world.to_rl();
  LowStateMsg other = robot_message(1);
  other.mode_machine(4);
  seal(other);
  for (int i = 0; i < 3; ++i) world.state.Write(other);  // three, because DDS may drop one that is overwritten
  world.expect_damping();
  world.exit();
}

void foreign_command(World& world) {
  // a foreign program before arming: refused
  JointCommand zero{};
  world.foreign.Write(encode(zero));
  wait_ms(50);
  const std::size_t start = world.count();
  world.input.handle_key('a');
  wait_ms(200);
  CHECK(world.count() == start);
  wait_ms(400);
  world.input.handle_key('a');
  wait_ms(200);
  CHECK(world.count() > start);
  world.to_rl();
  const std::int64_t sent = now_ns();
  world.foreign.Write(encode(zero));
  wait_ms(300);
  CHECK(world.loop_ended && world.controller->lost_authority());
  CHECK(world.last().time_ns - sent < 15'000'000);  // silent within a cycle
}

void stop_during_inference(World& world) {
  world.to_rl();
  world.inference_ms = 8;
  wait_ms(100);
  for (int i = 0; i < 2000 && !world.inferring; ++i) std::this_thread::sleep_for(std::chrono::microseconds(100));
  wait_ms(1);
  const std::size_t start = world.count();
  world.input.handle_key('f');  // an activation before the stop must not act after it
  world.input.handle_key(' ');
  wait_ms(100);
  for (const auto& command : world.since(start)) CHECK(command.damping());  // not even the target being computed
  world.expect_damping();

  // the same with the stop of the remote, pressed for 4 ms during an inference
  world.inference_ms = 0;
  world.to_rl();
  world.inference_ms = 8;
  wait_ms(100);
  for (int i = 0; i < 2000 && !world.inferring; ++i) std::this_thread::sleep_for(std::chrono::microseconds(100));
  world.input.handle_key('f');
  world.stop_chord = true;
  wait_ms(4);
  world.stop_chord = false;
  wait_ms(50);
  world.expect_damping();
  world.exit();
}

void direct_rl(World& world) {
  world.input.handle_key('a');
  wait_ms(200);
  for (const auto& command : world.since(0)) CHECK(command.policy());  // from the very first command
  CHECK(world.count() > 15);
  world.exit();
}

}  // namespace

int main(int argc, char** argv) {
  const std::string name = argc == 2 ? argv[1] : "";
  auto& world = *new World(name == "direct_rl");
  if (name == "normal") normal(world);
  else if (name == "policy_faults") policy_faults(world);
  else if (name == "state_faults") state_faults(world);
  else if (name == "foreign_command") foreign_command(world);
  else if (name == "stop_during_inference") stop_during_inference(world);
  else if (name == "direct_rl") direct_rl(world);
  else CHECK(false);
  if (world.loop_ended) std::printf("%s", world.controller->report().c_str());
  std::printf("test_loopback %s: %d checks, %d failures\n", name.c_str(), g_checks, g_failures);
  finish_process(g_failures == 0 ? 0 : 1);
}
