// Text output, CSV file and timing statistics of the controller. The control loop only hands over copies; printing and
// file writing happen in a separate thread, so that a slow disk or terminal never delays a command.
#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "fsm.hpp"
#include "io.hpp"
#include "types.hpp"

namespace g1 {

// Duration histogram with bins of 0.01 ms up to 100 ms. Fixed memory, so adding a value costs the same for ever.
class DurationStats {
 public:
  void add(std::int64_t ns);
  std::string text() const;  // "n .. mean .. p50 .. p99 .. p99.9 .. max .. ms, p95 .. ms"

 private:
  double quantile_ms(double q) const;
  std::vector<std::uint32_t> bins_ = std::vector<std::uint32_t>(10001);  // the last bin holds everything above 100 ms
  std::uint64_t count_ = 0;
  double sum_ns_ = 0;
  std::int64_t max_ns_ = 0;
};

// One control cycle, one line of the CSV file.
struct CycleRecord {
  std::uint64_t cycle = 0;
  std::int64_t start_ns = 0;
  Mode mode = Mode::Idle;    // at the end of the cycle
  bool sent = false;         // a command left in this cycle
  bool policy_step = false;  // velocity, q_target and action are valid
  int rl_entry = 0;          // number of the RL episode
  RobotState state;          // measured values the cycle worked with
  TorsoImu torso;
  std::int64_t state_age_ns = 0;  // at the time of sending
  VelocityCommand velocity;
  JointArray q_target{};             // joint order
  std::array<float, kJoints> action{};  // policy order
  std::int64_t observation_ns = 0, inference_ns = 0, send_ns = 0, cycle_ns = 0;
};

class ControllerLog {
 public:
  // `joint_names` for the header. Empty `csv_file` = no file. Throws if the file exists or cannot be created.
  ControllerLog(const std::vector<std::string>& joint_names, const std::string& csv_file);

  void start();
  void stop();  // writes everything that is left and ends the thread

  void message(const std::string& text);  // printed as "g1_ctrl: <text>"
  void add(const CycleRecord& record);
  std::uint64_t dropped() const { return dropped_; }  // records and messages lost: disk or terminal too slow

 private:
  void run();
  void write(const CycleRecord& record);

  static constexpr std::size_t kMaxWaiting = 1000;  // records (10 s), and also messages

  std::mutex mutex_;  // protects the next four
  std::condition_variable changed_;
  std::vector<CycleRecord> records_;
  std::vector<std::string> messages_;
  bool quit_ = false;

  std::atomic<std::uint64_t> dropped_{0};
  std::atomic<std::int64_t> last_cycle_ns_{0};
  std::ofstream file_;
  std::thread thread_;
};

}  // namespace g1
