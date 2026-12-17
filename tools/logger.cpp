// g1_logger: records the raw messages of the robot as CSV. Read-only: it only subscribes, and is not linked with the
// code that sends commands.
//
//   g1_logger sim|INTERFACE FILE.csv [EVERY]
//
// One line per EVERY-th LowState message (default 5 = 100 Hz), with every field of the message as received, also if it
// is invalid (column `check`), the decoded remote, and the newest torso IMU message. Ctrl-C ends the recording.
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include "gamepad.hpp"
#include "io.hpp"

namespace {

constexpr const char* kMotorColumns[] = {"mode",      "q",         "dq",        "ddq",        "tau_est",
                                         "temp_case", "temp_wind", "voltage",   "sensor_0",   "sensor_1",
                                         "status",    "reserve_0", "reserve_1", "reserve_2",  "reserve_3"};
constexpr const char* kButtons[] = {"r1", "l1", "start", "select", "r2", "l2",    "f1",   "f2",
                                    "a",  "b",  "x",     "y",      "up", "right", "down", "left"};

struct Sample {
  std::int64_t received_ns = 0;  // steady clock of this computer, at the start of the callback
  g1::LowStateMsg message;
  std::int64_t torso_received_ns = 0;
  g1::ImuMsg torso;
};

std::atomic<bool> stop{false};

// Shared with the SDK callbacks, which can run until the process ends: static lifetime.
std::mutex mutex;
std::deque<Sample> waiting;
Sample newest_torso;  // only its torso part is used
std::uint64_t received = 0, lost = 0;

void write_imu_header(std::ostream& out, const std::string& name) {
  for (const char* field : {"qw", "qx", "qy", "qz", "gx", "gy", "gz", "ax", "ay", "az", "roll", "pitch", "yaw", "temp"}) {
    out << ',' << name << '_' << field;
  }
}

void write_imu(std::ostream& out, const g1::ImuMsg& imu) {
  for (float v : imu.quaternion()) out << ',' << v;
  for (float v : imu.gyroscope()) out << ',' << v;
  for (float v : imu.accelerometer()) out << ',' << v;
  for (float v : imu.rpy()) out << ',' << v;
  out << ',' << imu.temperature();
}

void write_header(std::ostream& out) {
  out << "received_ns,check,version_0,version_1,mode_pr,mode_machine,tick,crc";
  write_imu_header(out, "pelvis");
  for (int slot = 0; slot < g1::kMotorSlots; ++slot) {
    for (const char* column : kMotorColumns) out << ",m" << slot << '_' << column;
  }
  for (int i = 0; i < 40; ++i) out << ",remote_" << i;
  for (int i = 0; i < 4; ++i) out << ",reserve_" << i;
  for (const char* button : kButtons) out << ",button_" << button;
  out << ",lx,ly,rx,ry,l2_axis,torso_received_ns";
  write_imu_header(out, "torso");
  out << '\n';
}

void write_row(std::ostream& out, const Sample& sample) {
  const auto& m = sample.message;
  g1::RobotState unused;
  out << sample.received_ns << ',' << g1::to_string(g1::decode(m, unused)) << ',' << m.version()[0] << ','
      << m.version()[1] << ',' << int{m.mode_pr()} << ',' << int{m.mode_machine()} << ',' << m.tick() << ',' << m.crc();
  write_imu(out, m.imu_state());
  for (const auto& motor : m.motor_state()) {
    out << ',' << int{motor.mode()} << ',' << motor.q() << ',' << motor.dq() << ',' << motor.ddq() << ','
        << motor.tau_est() << ',' << motor.temperature()[0] << ',' << motor.temperature()[1] << ',' << motor.vol();
    for (auto v : motor.sensor()) out << ',' << v;
    out << ',' << motor.motorstate();
    for (auto v : motor.reserve()) out << ',' << v;
  }
  for (auto v : m.wireless_remote()) out << ',' << int{v};
  for (auto v : m.reserve()) out << ',' << v;
  const g1::Gamepad pad = g1::decode_gamepad(m.wireless_remote());
  for (int i = 0; i < 16; ++i) out << ',' << pad.pressed(static_cast<g1::Button>(i));
  out << ',' << pad.lx << ',' << pad.ly << ',' << pad.rx << ',' << pad.ry << ',' << pad.l2;
  out << ',' << sample.torso_received_ns;
  write_imu(out, sample.torso);
  out << '\n';
}

int run(const std::string& network, const std::string& path, int every) {
  if (std::filesystem::exists(path)) throw std::runtime_error("file exists already: " + path);
  std::ofstream file(path);
  if (!file) throw std::runtime_error("cannot create " + path);
  file.precision(9);
  write_header(file);

  if (network == "sim") {
    g1::open_simulation_network();
  } else {
    g1::open_hardware_network(0, network);
  }
  // Never destroyed: a callback may still run when the program ends.
  auto& torso = *new unitree::robot::ChannelSubscriber<g1::ImuMsg>(g1::kTorsoImuTopic);
  torso.InitChannel([](const void* message) {
    const std::lock_guard<std::mutex> lock(mutex);
    newest_torso.torso_received_ns = g1::now_ns();
    newest_torso.torso = *static_cast<const g1::ImuMsg*>(message);
  });
  auto& state = *new unitree::robot::ChannelSubscriber<g1::LowStateMsg>(g1::kLowStateTopic);
  state.InitChannel([every](const void* message) {
    const std::int64_t now = g1::now_ns();
    const std::lock_guard<std::mutex> lock(mutex);
    if (received++ % static_cast<std::uint64_t>(every) != 0) return;
    if (waiting.size() >= 1000) {  // the disk is too slow
      ++lost;
      return;
    }
    waiting.push_back({now, *static_cast<const g1::LowStateMsg*>(message), newest_torso.torso_received_ns,
                       newest_torso.torso});
  });

  std::printf("g1_logger: recording to %s, Ctrl-C ends\n", path.c_str());
  std::fflush(stdout);
  std::uint64_t written = 0;
  for (bool last = false; !last;) {
    last = stop;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::deque<Sample> samples;
    {
      const std::lock_guard<std::mutex> lock(mutex);
      samples.swap(waiting);
    }
    for (const auto& sample : samples) write_row(file, sample);
    written += samples.size();
    if (!file) throw std::runtime_error("cannot write " + path);
  }
  file.close();
  const std::lock_guard<std::mutex> lock(mutex);
  std::printf("g1_logger: %llu messages received, %llu lines written, %llu lost\n",
              static_cast<unsigned long long>(received), static_cast<unsigned long long>(written),
              static_cast<unsigned long long>(lost));
  return received == 0 ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
  const int every = argc == 4 ? std::atoi(argv[3]) : 5;
  if (argc < 3 || argc > 4 || every < 1) {
    std::fprintf(stderr, "g1_logger sim|INTERFACE FILE.csv [EVERY]   (read-only; sim = simulator on this computer)\n");
    return 2;
  }
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) std::signal(signal, [](int) { stop = true; });
  int code = 1;
  try {
    code = run(argv[1], argv[2], every);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "g1_logger: %s\n", error.what());
  }
  g1::finish_process(code);
}
