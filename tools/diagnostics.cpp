// g1_diagnostics: is the robot in the condition the controller expects? Read-only: it only subscribes and asks the
// motion service for its state (CheckMode). It is not linked with the code that sends commands.
//
//   g1_diagnostics sim|INTERFACE [SECONDS]
//
// Listens for SECONDS (default 5) and prints one report. Exit code 0 = no line says PROBLEM.
#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>

#include "g1_23dof/authority.hpp"
#include "g1_23dof/gamepad.hpp"
#include "g1_23dof/io.hpp"

// This program only listens to rt/lowcmd. The SDK's channel class has a Write for every message type it is used with,
// even when no writer is ever created, which would put a LowCmd writer into this binary. For this program only (the
// specialization is in no other translation unit and must come before any use of the channel), Write sends nothing.
// tests/test_no_sending_code.sh checks the binary.
template <>
bool unitree::common::DdsTopicChannel<unitree_hg::msg::dds_::LowCmd_>::Write(const unitree_hg::msg::dds_::LowCmd_&,
                                                                          int64_t) {
  return false;
}

namespace {

// Shared with the SDK callbacks, which can run until the process ends: static lifetime.
std::mutex mutex;
using ImuMsg = unitree_hg::msg::dds_::IMUState_;
g1::LowStateMsg newest, newest_valid;
g1::StateSnapshot latest;  // newest valid sample and longest gap, kept by the rule of StateReader (detail::add_valid)
ImuMsg torso;
std::uint64_t received = 0, rejected = 0, torso_received = 0, commands = 0, packet_changes = 0;
std::uint16_t buttons_seen = 0;
g1::Reject last_reject = g1::Reject::None;
bool counting = false;  // the counts above start where 253b6e3 started its second LowState subscriber

int problems = 0;

// One line of the report. Without `ok` the line is information only.
void line(const char* verdict, const char* name, const char* format, ...) {
  std::printf("%-8s %-16s ", verdict, name);
  va_list arguments;
  va_start(arguments, format);
  std::vprintf(format, arguments);
  va_end(arguments);
  std::printf("\n");
}
const char* verdict(bool ok) {
  problems += ok ? 0 : 1;
  return ok ? "ok" : "PROBLEM";
}

void report(const g1::AuthorityStatus& service, bool hardware, double seconds) {
  const std::lock_guard<std::mutex> lock(mutex);
  const g1::StateSnapshot robot = latest;  // under the same lock as the counters: one consistent picture
  const double rate = static_cast<double>(received) / seconds;
  line(verdict(received > 0), "LowState", "%llu messages, %.0f per second", static_cast<unsigned long long>(received), rate);
  if (received == 0) return;

  line(verdict(newest.mode_pr() == g1::kModePr), "ankle mode", "mode_pr %d, expected %d (pitch / roll)",
       int{newest.mode_pr()}, int{g1::kModePr});
  line(verdict(rejected == 0), "validity", "%llu valid, %llu rejected%s%s",
       static_cast<unsigned long long>(received - rejected), static_cast<unsigned long long>(rejected), rejected > 0 ? ", last reason: " : "",
       rejected > 0 ? g1::to_string(last_reject) : "");
  if (robot.received_ns == 0) return;  // nothing valid to look at

  // That of the newest valid message: g1_ctrl sends it back in LowCmd, as the Unitree SDK does. Its motor slots are
  // those of the G1 23-DoF, which reports 4 (also one that is type 10 in the Explore app).
  line("info", "machine type", "mode_machine %d (sent back unchanged in LowCmd; the slots of g1_ctrl are the G1 23-DoF's)",
       int{robot.mode_machine});

  const std::int64_t gap_ns = std::max(robot.longest_gap_ns, g1::now_ns() - robot.received_ns);
  line(verdict(gap_ns <= g1::kStateTimeoutNs), "freshness", "longest time without a valid message %.1f ms",
       static_cast<double>(gap_ns) * 1e-6);

  int enabled = 0, hottest = 0, unused_active = 0;
  for (int slot = 0; slot < g1::kMotorSlots; ++slot) {
    const auto& motor = newest_valid.motor_state()[static_cast<std::size_t>(slot)];
    const auto joint = std::find(g1::kJointSlots.begin(), g1::kJointSlots.end(), slot);
    if (joint == g1::kJointSlots.end()) {
      unused_active += motor.mode() != 0 ? 1 : 0;
    } else {
      enabled += motor.mode() == 1 ? 1 : 0;
    }
  }
  // Information only: whether the motors report mode 1 before the first command of a program is not known.
  line("info", "motor slots", "%d of %d joints report mode 1, %d slots without a motor report a mode", enabled,
       g1::kJoints, unused_active);
  const auto motor_of = [](int joint) {
    return newest_valid.motor_state()[static_cast<std::size_t>(g1::kJointSlots[joint])];
  };
  const auto winding_temperature = [&](int joint) { return int{motor_of(joint).temperature()[1]}; };
  for (int i = 0; i < g1::kJoints; ++i) {
    const auto error = motor_of(i).motorstate();  // 0 = no error
    if (error != 0) line(verdict(false), "motor status", "%s: 0x%x", g1::kJointNames[i], error);
    if (winding_temperature(i) > winding_temperature(hottest)) hottest = i;
  }
  line("info", "temperature", "hottest winding: %s, %d deg C", g1::kJointNames[hottest], winding_temperature(hottest));

  const auto gravity = g1::projected_gravity(robot.state.quaternion);
  line("info", "pelvis IMU", "tilt %.3f rad, gravity in the pelvis frame (%.2f, %.2f, %.2f), gyro (%.2f, %.2f, %.2f) rad/s",
       std::acos(std::clamp(-gravity[2], -1.0, 1.0)), gravity[0], gravity[1], gravity[2], robot.state.gyro[0],
       robot.state.gyro[1], robot.state.gyro[2]);
  if (torso_received == 0) {
    line("info", "torso IMU", "no message (not used for control)");
  } else {
    const auto torso_gravity = g1::projected_gravity(torso.quaternion());
    line("info", "torso IMU", "tilt %.3f rad", std::acos(std::clamp(-torso_gravity[2], -1.0, 1.0)));
  }
  // The raw packet, too: whether it shows that the gamepad is switched off has to be found out on the robot.
  const g1::Gamepad& pad = robot.gamepad;
  line("info", "gamepad", "buttons seen 0x%04x, sticks (%.2f, %.2f) (%.2f, %.2f)", buttons_seen, pad.lx, pad.ly, pad.rx,
       pad.ry);
  std::string packet;
  for (const std::uint8_t byte : newest_valid.wireless_remote()) {
    char hex[4];
    std::snprintf(hex, sizeof hex, " %02x", byte);
    packet += hex;
  }
  line("info", "gamepad packet", "changed %llu times, last:%s", static_cast<unsigned long long>(packet_changes),
       packet.c_str());

  // Positions, so that a person can compare them with the robot: zero offsets and signs cannot be checked by software.
  for (int i = 0; i < g1::kJoints; ++i) {
    line("info", "joint", "slot %2d %-27s q %7.3f rad, dq %7.3f rad/s", g1::kJointSlots[i], g1::kJointNames[i],
         robot.state.q[i], robot.state.dq[i]);
  }

  // While the motion service is active, LowCmd may be its own (seen on the robot: about 1 kHz with mode "ai"). Who sends
  // it cannot be seen here; g1_ctrl starts only if every LowCmd has stopped after the release.
  const bool service_active = hardware && service.answered && g1::now_ns() - service.checked_ns <= g1::kAuthorityMaxAgeNs &&
                              !service.active_mode.empty();
  if (commands > 0 && service_active) {
    line("info", "LowCmd", "%llu messages; the motion service is active now (it may send them; they must stop after the "
         "release)", static_cast<unsigned long long>(commands));
  } else {
    line(verdict(commands == 0), "LowCmd", "%llu messages from a program that commands the motors",
         static_cast<unsigned long long>(commands));
  }
  if (!hardware) {
    line("info", "motion service", "not asked in simulation");
  } else if (!service.answered || g1::now_ns() - service.checked_ns > g1::kAuthorityMaxAgeNs) {
    line(verdict(false), "motion service", "no answer");
  } else if (!service.active_mode.empty()) {  // expected before g1_ctrl: it releases the service after HARDWARE
    line("info", "motion service", "active mode: %s (g1_ctrl releases it)", service.active_mode.c_str());
  } else {
    line(verdict(true), "motion service", "active mode: none");
  }
}

int run(const std::string& network, int seconds) {
  const bool hardware = network != "sim";
  if (hardware) {
    g1::open_hardware_network(network);
  } else {
    g1::open_simulation_network();
  }
  // Never destroyed: a callback may still run when the program ends.
  auto& service = *new g1::MotionServiceMonitor;
  auto& torso_imu = *new unitree::robot::ChannelSubscriber<ImuMsg>("rt/secondary_imu");
  auto& raw = *new unitree::robot::ChannelSubscriber<g1::LowStateMsg>(g1::kLowStateTopic);
  auto& lowcmd = *new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowCmd_>("rt/lowcmd");
  // LowState is followed from here, where StateReader started in 253b6e3; it is counted from after the start of the
  // motion service monitor, where the second subscriber started. The report covers the same times as before.
  raw.InitChannel([](const void* message) {
    const auto& arrived = *static_cast<const g1::LowStateMsg*>(message);
    const std::lock_guard<std::mutex> lock(mutex);
    if (!counting) {  // what StateReader did: the newest valid sample and the longest gap only
      g1::RobotState state;
      if (g1::decode(arrived, state) == g1::Reject::None) g1::detail::add_valid(latest, arrived, state, g1::now_ns());
      return;
    }
    newest = arrived;
    buttons_seen = static_cast<std::uint16_t>(buttons_seen | g1::decode_gamepad(newest.wireless_remote()).buttons);
    ++received;
    g1::RobotState state;
    const g1::Reject result = g1::decode(newest, state);
    if (result == g1::Reject::None) {
      packet_changes += newest.wireless_remote() != newest_valid.wireless_remote() ? 1 : 0;
      newest_valid = newest;
      g1::detail::add_valid(latest, newest, state, g1::now_ns());
    } else {
      ++rejected;
      last_reject = result;
    }
  });
  if (hardware) service.start();
  {
    const std::lock_guard<std::mutex> lock(mutex);
    counting = true;
  }
  torso_imu.InitChannel([](const void* message) {
    const std::lock_guard<std::mutex> lock(mutex);
    torso = *static_cast<const ImuMsg*>(message);
    ++torso_received;
  });
  lowcmd.InitChannel([](const void*) {
    const std::lock_guard<std::mutex> lock(mutex);
    ++commands;
  });
  std::printf("g1_diagnostics: listening for %d s\n", seconds);
  std::fflush(stdout);
  std::this_thread::sleep_for(std::chrono::seconds(seconds));
  report(service.latest(), hardware, seconds);
  std::printf("g1_diagnostics: %d problem(s)\n", problems);
  return problems == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  const int seconds = argc == 3 ? std::atoi(argv[2]) : 5;
  if (argc < 2 || argc > 3 || seconds < 1) {
    std::fprintf(stderr, "g1_diagnostics sim|INTERFACE [SECONDS]   (read-only; sim = simulator on this computer)\n");
    return 2;
  }
  int code = 1;
  try {
    code = run(argv[1], seconds);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "g1_diagnostics: %s\n", error.what());
  }
  g1::finish_process(code);
}
