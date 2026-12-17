#include "controller_log.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <utility>

namespace g1 {

// --------------------------------------------------------------------------------------------------- DurationStats

void DurationStats::add(std::int64_t ns) {
  ns = std::max<std::int64_t>(ns, 0);
  ++bins_[std::min(static_cast<std::size_t>(ns / 10'000), bins_.size() - 1)];
  ++count_;
  sum_ns_ += static_cast<double>(ns);
  max_ns_ = std::max(max_ns_, ns);
}

double DurationStats::quantile_ms(double q) const {
  const auto wanted = static_cast<std::uint64_t>(std::ceil(q * static_cast<double>(count_)));
  std::uint64_t seen = 0;
  for (std::size_t i = 0; i < bins_.size() && count_ > 0; ++i) {
    seen += bins_[i];
    if (seen >= wanted) return static_cast<double>(i + 1) * 0.01;  // upper edge of the bin
  }
  return 0;
}

std::string DurationStats::text() const {
  char text[200];
  std::snprintf(text, sizeof text, "n %llu mean %.3f p50 %.2f p99 %.2f p99.9 %.2f max %.3f ms, p95 %.2f ms",
                static_cast<unsigned long long>(count_), count_ > 0 ? sum_ns_ / static_cast<double>(count_) * 1e-6 : 0.0,
                quantile_ms(0.5), quantile_ms(0.99), quantile_ms(0.999), static_cast<double>(max_ns_) * 1e-6,
                quantile_ms(0.95));
  return text;
}

// --------------------------------------------------------------------------------------------------- ControllerLog

ControllerLog::ControllerLog(const std::vector<std::string>& joint_names, const std::string& csv_file) {
  records_.reserve(kMaxWaiting);
  if (csv_file.empty()) return;
  if (std::filesystem::exists(csv_file)) throw std::runtime_error("log file exists already: " + csv_file);
  file_.open(csv_file);
  if (!file_) throw std::runtime_error("cannot create " + csv_file);
  file_.precision(9);  // enough to restore every float exactly

  // q, dq: measured. tau_est: estimated by the motors. target: of the policy, before sending. action: raw policy output.
  file_ << "cycle,mono_s,mode,sent,policy_step,rl_entry,tick,state_age_ms,qw,qx,qy,qz,gx,gy,gz,ax,ay,az";
  for (const char* prefix : {"q_", "dq_", "tau_est_"}) {
    for (const auto& joint : joint_names) file_ << ',' << prefix << joint;
  }
  file_ << ",torso_mono_s,torso_qw,torso_qx,torso_qy,torso_qz,torso_gx,torso_gy,torso_gz,vx,vy,wz";
  for (const auto& joint : joint_names) file_ << ",target_" << joint;
  for (int i = 0; i < kJoints; ++i) file_ << ",action_" << i;
  file_ << ",observation_ms,inference_ms,send_ms,cycle_ms\n";
}

void ControllerLog::start() {
  thread_ = std::thread([this] { run(); });
}

void ControllerLog::stop() {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    quit_ = true;
  }
  changed_.notify_one();
  if (thread_.joinable()) thread_.join();
}

void ControllerLog::message(const std::string& text) {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (messages_.size() < kMaxWaiting) {
      messages_.push_back(text);
    } else {
      ++dropped_;  // the terminal does not take any more output
    }
  }
  changed_.notify_one();
}

void ControllerLog::add(const CycleRecord& record) {
  last_cycle_ns_ = now_ns();
  if (!file_.is_open()) return;
  const std::lock_guard<std::mutex> lock(mutex_);  // held by the other side only for a swap of two vectors
  if (records_.size() < kMaxWaiting) {
    records_.push_back(record);
  } else {
    ++dropped_;
  }
}

void ControllerLog::run() {
  std::vector<CycleRecord> records;
  std::vector<std::string> messages;
  records.reserve(kMaxWaiting);
  bool stall_reported = false;
  for (bool quit = false; !quit;) {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      changed_.wait_for(lock, std::chrono::milliseconds(20), [this] { return quit_ || !messages_.empty(); });
      records.swap(records_);
      messages.swap(messages_);
      quit = quit_;
    }
    for (const auto& text : messages) std::printf("g1_ctrl: %s\n", text.c_str());

    // While the control loop hangs in the inference or in DDS it cannot send a new command or report anything: say so from here.
    const std::int64_t last_cycle = last_cycle_ns_;
    const bool stalled = !quit && last_cycle != 0 && now_ns() - last_cycle > 100'000'000;
    if (stalled && !stall_reported) {
      std::printf("g1_ctrl: WARNING: the control loop is blocked: no new command, no stop\n");
    }
    stall_reported = stalled;
    std::fflush(stdout);

    for (const auto& record : records) write(record);
    records.clear();
    messages.clear();
  }
  if (file_.is_open()) file_.close();
}

void ControllerLog::write(const CycleRecord& r) {
  const auto list = [this](const auto& values) {
    for (const auto value : values) file_ << ',' << value;
  };
  const auto ms = [](std::int64_t ns) { return static_cast<double>(ns) * 1e-6; };
  const auto seconds = [](std::int64_t ns) { return std::to_string(static_cast<double>(ns) * 1e-9); };
  file_ << r.cycle << ',' << seconds(r.start_ns) << ',' << to_string(r.mode) << ',' << r.sent << ',' << r.policy_step
        << ',' << r.rl_entry << ',' << r.state.tick << ',' << ms(r.state_age_ns);
  list(r.state.quaternion);
  list(r.state.gyro);
  list(r.state.acc);
  list(r.state.q);
  list(r.state.dq);
  list(r.state.tau_est);
  file_ << ',' << seconds(r.torso.received_ns);
  list(r.torso.quaternion);
  list(r.torso.gyro);
  file_ << ',' << r.velocity.vx << ',' << r.velocity.vy << ',' << r.velocity.wz;
  list(r.q_target);
  list(r.action);
  file_ << ',' << ms(r.observation_ns) << ',' << ms(r.inference_ns) << ',' << ms(r.send_ns) << ',' << ms(r.cycle_ns)
        << '\n';
}

}  // namespace g1
