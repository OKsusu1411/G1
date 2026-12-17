#ifndef _POLICY_H
#define _POLICY_H

#include "pd_controller.hpp"

#include <onnxruntime_cxx_api.h>

#include <array>
#include <chrono>
#include <string>
#include <vector>

namespace g1 {

struct ControlTiming {
  std::chrono::steady_clock::duration control_period;
  int policy_decimation;
  std::chrono::duration<double> policy_period;
};

ControlTiming load_control_timing(const YAML::Node& config);

class ObservationBuilder {
 public:
  ObservationBuilder(const YAML::Node& config, std::size_t model_input_width);
  void reset();
  std::vector<float>& step(const JointState& state, const std::array<float, 4>& quaternion,
                           const std::array<float, 3>& gyro);
  PolicyAction commit_action(const PolicyAction& raw_action);

 private:
  struct Agent {
    std::vector<std::size_t> joints;
    std::vector<float> history;
  };

  std::array<Agent, 2> agents_;
  std::array<float, joint_count> q_default_{};
  std::array<float, 3> velocity_command_{};
  int phase_steps_ = 0;
  int phase_step_ = 0;
  PolicyAction raw_previous_{};
  std::vector<float> observations_;
};

class OnnxRunner {
 public:
  explicit OnnxRunner(const YAML::Node& config);
  std::size_t input_width() const;
  PolicyAction run(std::vector<float>& observations);

 private:
  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "g1_policy"};
  Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  Ort::Session session_{nullptr};
  std::string input_name_;
  std::string output_name_;
  std::size_t input_width_ = 0;
};

}  // namespace g1

#endif  // _POLICY_H
