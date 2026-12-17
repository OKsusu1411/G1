// The read-only programs against a fake robot (domain 1 / lo): what they report and record, and that they send nothing.
//   test_tools G1_DIAGNOSTICS G1_LOGGER
#include <sys/wait.h>

#include <atomic>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "check.hpp"
#include "command_publisher.hpp"
#include "robot_message.hpp"

using namespace g1;

namespace {

std::atomic<int> lowcmds{0}, fault{0};  // fault 1: another machine type; 2: every 10th message corrupt, motor error

void fake_robot(unitree::robot::ChannelPublisher<LowStateMsg>& publisher) {
  auto next = std::chrono::steady_clock::now();
  for (std::uint32_t tick = 1;; ++tick) {
    JointArray q{};
    q[16] = 1.25F;  // left elbow, slot 18
    LowStateMsg message = robot_message(tick, q);
    message.motor_state()[26].temperature()[1] = 61;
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
  if (argc != 3) return 2;
  const std::string diagnostics = argv[1], logger = argv[2];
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
  CHECK(says("mode_machine 10, expected 10") && says("0 rejected") && says("right_wrist_roll_joint, 61 deg C"));
  CHECK(says("slot 18 left_elbow_joint") && says("q   1.250 rad") && says("0 problem(s)"));

  fault = 1;
  CHECK(run(diagnostics + " sim 1") == 1);
  CHECK(says("PROBLEM  machine type     mode_machine 4, expected 10") && says("last reason: mode_machine is not 10"));
  fault = 2;
  CHECK(run(diagnostics + " sim 1") == 1);
  CHECK(says("PROBLEM  validity") && says("last reason: crc") && says("PROBLEM  motor status     left_knee_joint: 0x80"));

  const std::string file = "/tmp/g1_test_log_" + std::to_string(getpid()) + ".csv";
  run("timeout -s INT 2 " + logger + " sim " + file + " 1");  // Ctrl-C after 2 s
  CHECK(says("0 lost"));
  CHECK(lowcmds == 0);  // none of the programs has sent a command

  std::ifstream csv(file);
  std::string text;
  std::getline(csv, text);
  std::vector<std::string> names;
  std::stringstream header(text);
  for (std::string name; std::getline(header, name, ',');) names.push_back(name);
  int lines = 0, invalid = 0;
  long long previous_ns = 0, previous_tick = 0;
  while (std::getline(csv, text)) {
    std::map<std::string, std::string> row;
    std::stringstream line(text);
    std::size_t column = 0;
    for (std::string value; std::getline(line, value, ','); ++column) row[names.at(column)] = value;
    CHECK(column == names.size());
    ++lines;
    invalid += row["check"] == "crc" ? 1 : 0;
    CHECK((row["check"] == "crc") == (std::stoll(row["tick"]) % 10 == 0));  // invalid messages are recorded as such
    CHECK(row["m18_q"] == "1.25" && row["m26_temp_wind"] == "61" && row["m3_status"] == "128" && row["mode_machine"] == "10");
    CHECK(std::stoll(row["received_ns"]) > previous_ns && std::stoll(row["tick"]) > previous_tick);
    previous_ns = std::stoll(row["received_ns"]);
    previous_tick = std::stoll(row["tick"]);
  }
  std::remove(file.c_str());
  std::printf("logger: %d lines, %d of them invalid\n", lines, invalid);
  CHECK(lines > 700 && invalid > 50);

  fault = 0;
  std::thread([&] {
    while (true) {
      other_program.Write(encode(JointCommand{}));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }).detach();
  CHECK(run(diagnostics + " sim 1") == 1);
  CHECK(says("PROBLEM  LowCmd"));
  std::printf("test_tools: %d checks, %d failures\n", g_checks, g_failures);
  finish_process(g_failures == 0 ? 0 : 1);
}
