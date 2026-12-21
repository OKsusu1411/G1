// g1_diagnostics against a fake robot (domain 1 / lo): what it reports, and that it sends nothing.
//   test_tools G1_DIAGNOSTICS
#include <sys/wait.h>

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include "check.hpp"
#include "g1_23dof/io.hpp"
#include "robot_message.hpp"

using namespace g1;

namespace {

// fault 1: another mode_machine; 2: every 10th message corrupt, motor error; 3: every 10th message a dq not finite
// (CRC valid)
std::atomic<int> lowcmds{0}, fault{0};
std::atomic<std::int64_t> pause_at_ns{0};  // once at this time: no LowState for 150 ms, then on at the normal rate
std::atomic<bool> buttons{false};         // L2 + F1 + B held

void fake_robot(unitree::robot::ChannelPublisher<LowStateMsg>& publisher) {
  auto next = std::chrono::steady_clock::now();
  for (std::uint32_t tick = 1;; ++tick) {
    JointArray q{};
    q[16] = 1.25F;  // left elbow, slot 18
    LowStateMsg message = robot_message(tick, q);
    message.motor_state()[26].temperature()[1] = 61;
    const float sticks[5] = {0.1F, 0.2F, 0.3F, 0.4F, 0.5F};  // lx, rx, ry, l2, ly
    std::memcpy(message.wireless_remote().data() + 4, sticks, sizeof sticks);
    if (buttons) message.wireless_remote() = gamepad_packet({Button::L2, Button::F1, Button::B});
    if (fault == 1) message.mode_machine(5);
    if (fault == 2) message.motor_state()[3].motorstate(0x80);
    if (fault == 3 && tick % 10 == 0) message.motor_state()[3].dq(std::nanf(""));
    seal(message);
    if (fault == 2 && tick % 10 == 0) message.crc(message.crc() + 1);
    publisher.Write(message);
    if (pause_at_ns != 0 && now_ns() >= pause_at_ns) {
      pause_at_ns = 0;
      std::this_thread::sleep_for(std::chrono::milliseconds(150));
      next = std::chrono::steady_clock::now();
    }
    std::this_thread::sleep_until(next += std::chrono::milliseconds(2));
  }
}

std::string output;
int run(const std::string& command) {
  output.clear();
  FILE* pipe = popen(("timeout -k 5 10 " + command + " 2>&1").c_str(), "r");
  char buffer[512];
  while (std::fgets(buffer, sizeof buffer, pipe) != nullptr) output += buffer;
  const int status = pclose(pipe);
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}
bool says(const std::string& text) {
  if (output.find(text) != std::string::npos) return true;
  std::printf("'%s' is not in:\n%s", text.c_str(), output.c_str());
  return false;
}

// The longest time without a valid message that the last report gives, in ms (-1 without one).
double longest_gap_ms() {
  const std::string key = "longest time without a valid message ";
  const auto at = output.find(key);
  return at == std::string::npos ? -1.0 : std::strtod(output.c_str() + at + key.size(), nullptr);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  const std::string diagnostics = argv[1];
  open_simulation_network();
  auto& state = *new unitree::robot::ChannelPublisher<LowStateMsg>(kLowStateTopic);
  auto& other_program = *new unitree::robot::ChannelPublisher<LowCmdMsg>(kLowCmdTopic);
  auto& monitor = *new unitree::robot::ChannelSubscriber<LowCmdMsg>(kLowCmdTopic);
  state.InitChannel();
  other_program.InitChannel();
  monitor.InitChannel([](const void*) { ++lowcmds; });

  CHECK(run(diagnostics + " sim 1") == 1);  // no robot
  CHECK(says("PROBLEM  LowState"));
  std::thread([&] { fake_robot(state); }).detach();

  CHECK(run(diagnostics + " sim 2") == 0);
  CHECK(says("info     machine type     mode_machine 4 (sent back unchanged in LowCmd") && says("valid, 0 rejected") &&
        says("right_wrist_roll_joint, 61 deg C"));
  CHECK(says("slot 18 left_elbow_joint") && says("q   1.250 rad") && says("0 problem(s)"));
  CHECK(says("sticks (0.10, 0.50) (0.20, 0.30)"));
  CHECK(says("gamepad packet   changed 1 times, last: 00 00 00 00 cd cc cc 3d"));
  CHECK(says("buttons seen 0x0000,"));
  CHECK(says("ok       freshness"));
  buttons = true;
  CHECK(run(diagnostics + " sim 1") == 0 && says("buttons seen 0x0260,"));
  buttons = false;

  fault = 1;
  CHECK(run(diagnostics + " sim 1") == 0);
  CHECK(says("info     machine type     mode_machine 5 (") && says("valid, 0 rejected"));  // shown, not rejected
  fault = 2;
  CHECK(run(diagnostics + " sim 1") == 1);
  CHECK(says("PROBLEM  validity") && says("last reason: crc") && says("PROBLEM  motor status     left_knee_joint: 0x80"));
  fault = 3;  // rejected for a value that is not finite: a problem, and the reason is shown
  CHECK(run(diagnostics + " sim 1") == 1);
  CHECK(says("PROBLEM  validity") && says("last reason: value not finite") && says("ok       freshness"));
  fault = 0;  // one gap early in the 2 s, then LowState as usual: only the remembered longest gap can be the problem,
  pause_at_ns = now_ns() + 700'000'000;  // and it is that gap, not the age of the newest message at the report
  CHECK(run(diagnostics + " sim 2") == 1);
  CHECK(says("PROBLEM  freshness") && says("valid, 0 rejected") && says(": 1 problem(s)") && pause_at_ns == 0);
  CHECK(longest_gap_ms() >= 140.0);

  CHECK(lowcmds == 0);  // it has not sent a command

  fault = 0;
  std::thread([&] {
    while (true) {
      other_program.Write(position_command(kRobotModeMachine, {}, {}, {}));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }).detach();
  CHECK(run(diagnostics + " sim 1") == 1);
  CHECK(says("PROBLEM  LowCmd"));
  std::printf("test_tools: %d checks, %d failures\n", g_checks, g_failures);
  finish_process(g_failures == 0 ? 0 : 1);
}
