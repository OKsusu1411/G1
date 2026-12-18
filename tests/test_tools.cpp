// g1_diagnostics against a fake robot (domain 1 / lo): what it reports, and that it sends nothing.
//   test_tools G1_DIAGNOSTICS
#include <sys/wait.h>

#include <atomic>
#include <cstring>
#include <string>
#include <thread>

#include "check.hpp"
#include "command_publisher.hpp"
#include "robot_message.hpp"

using namespace g1;

namespace {

std::atomic<int> lowcmds{0}, fault{0};  // fault 1: another machine type; 2: every 10th message corrupt, motor error
std::atomic<int> buttons{0};              // 1: the emergency stop L2 + F1 + B; 2: L2 + B only

void fake_robot(unitree::robot::ChannelPublisher<LowStateMsg>& publisher) {
  auto next = std::chrono::steady_clock::now();
  for (std::uint32_t tick = 1;; ++tick) {
    JointArray q{};
    q[16] = 1.25F;  // left elbow, slot 18
    LowStateMsg message = robot_message(tick, q);
    message.motor_state()[26].temperature()[1] = 61;
    const float sticks[5] = {0.1F, 0.2F, 0.3F, 0.4F, 0.5F};  // lx, rx, ry, l2, ly
    std::memcpy(message.wireless_remote().data() + 4, sticks, sizeof sticks);
    if (buttons == 1) message.wireless_remote() = gamepad_packet({Button::L2, Button::F1, Button::B});
    if (buttons == 2) message.wireless_remote() = gamepad_packet({Button::L2, Button::B});
    if (fault == 1) message.mode_machine(4);
    if (fault == 2) message.motor_state()[3].motorstate(0x80);
    seal(message);
    if (fault == 2 && tick % 10 == 0) message.crc(message.crc() + 1);
    publisher.Write(message);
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
  CHECK(says("ok       machine type     LowState mode_machine 10, g1_ctrl sends 10 in LowCmd") && says("0 rejected") &&
        says("right_wrist_roll_joint, 61 deg C"));
  CHECK(says("slot 18 left_elbow_joint") && says("q   1.250 rad") && says("0 problem(s)"));
  CHECK(says("sticks (0.10, 0.50) (0.20, 0.30)"));
  CHECK(says("gamepad packet   changed 1 times, last: 00 00 00 00 cd cc cc 3d"));
  CHECK(output.find("seen,") == std::string::npos);
  buttons = 2;
  CHECK(run(diagnostics + " sim 1") == 0 && output.find("emergency stop") == std::string::npos);  // L2 + B is not it
  buttons = 1;
  CHECK(run(diagnostics + " sim 1") == 0 && says("buttons seen 0x0260, emergency stop (L2 + F1 + B) seen"));
  buttons = 0;

  fault = 1;
  CHECK(run(diagnostics + " sim 1") == 1);
  CHECK(says("PROBLEM  machine type     LowState mode_machine 4, g1_ctrl sends 10 in LowCmd") &&
        says("0 rejected"));  // shown, not rejected
  fault = 2;
  CHECK(run(diagnostics + " sim 1") == 1);
  CHECK(says("PROBLEM  validity") && says("last reason: crc") && says("PROBLEM  motor status     left_knee_joint: 0x80"));

  CHECK(lowcmds == 0);  // it has not sent a command

  fault = 0;
  std::thread([&] {
    while (true) {
      other_program.Write(position_command({}, {}, {}));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }).detach();
  CHECK(run(diagnostics + " sim 1") == 1);
  CHECK(says("PROBLEM  LowCmd"));
  std::printf("test_tools: %d checks, %d failures\n", g_checks, g_failures);
  finish_process(g_failures == 0 ? 0 : 1);
}
