// The trained policy: robot state and velocity command in, joint targets out. Four steps, one class or function each:
//   ObservationBuilder   robot state -> observation vector with history and gait phase
//   OnnxRunner           observation -> raw action (ONNX Runtime, CPU)
//   action_to_target     raw action -> joint position target
//   Policy               the three above, called once per control cycle in RL
#ifndef G1_POLICY_HPP
#define G1_POLICY_HPP

#include <onnxruntime_cxx_api.h>

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

#include "g1_23dof/config.hpp"
#include "g1_23dof/types.hpp"

namespace g1 {

inline constexpr const char* kInputName = "observations";  // tensor names in the ONNX file
inline constexpr const char* kOutputName = "actions";

// Raw network output in policy order: 11 arm-agent values, then 12 leg-agent values (arm_joint_order, leg_joint_order).
using Action = std::array<float, kJoints>;

// Observation = [ arm agent | leg agent ] = [ 264 | 282 ].
// Each agent: current frame, then the 5 previous frames, oldest first. One frame with n joints (arm 11, leg 12):
//   [0, 3)            gyro in the pelvis frame [rad/s]
//   [3, 6)            projected gravity
//   [6, 9)            velocity command vx, vy, wz
//   [9, 11)           sin, cos of the gait phase
//   [11, 11+n)        q - q_default [rad]
//   [11+n, 11+2n)     dq [rad/s]
//   [11+2n, 11+3n)    previous raw action of this agent
class ObservationBuilder {
 public:
  explicit ObservationBuilder(const Config& config);

  // Start of an RL episode: phase 0, previous action 0, history all zeros, as in the training.
  void reset();

  // Observation of this control step. It also stores the frame in the history and advances the phase, so it must be
  // called exactly once per step, followed by set_previous_action().
  const std::vector<float>& step(const RobotState& state, const VelocityCommand& command);
  void set_previous_action(const Action& action) { previous_action_ = action; }

 private:
  struct Agent {
    std::vector<int> joints;         // joint index of each action entry
    std::size_t first_action = 0;    // where this agent's entries start in Action
    std::vector<float> history;      // previous frames, oldest first
  };
  std::array<Agent, 2> agents_;  // arm, leg
  JointArray q_default_{};
  std::size_t history_frames_;
  int steps_per_period_ = 0, phase_step_ = 0;
  Action previous_action_{};
  std::vector<float> observation_;
};

// One float32 tensor "observations" [1, 546] -> "actions" [1, 23]. The constructor runs the network once; ONNX Runtime
// throws if the file cannot be loaded or has other tensor names, types or sizes.
class OnnxRunner {
 public:
  explicit OnnxRunner(const Config& config);
  Action run(const std::vector<float>& observation);

 private:
  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "g1_policy"};
  Ort::Session session_{nullptr};
  Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
};

// q_target = q_default + action_scale * action, reordered from policy order to joint order. No clip, no clamp: the
// training has none.
JointArray action_to_target(const Config& config, const Action& action);

class Policy {
 public:
  using Inference = std::function<Action(const std::vector<float>&)>;

  // `inference` is OnnxRunner::run in the program; tests pass functions that are slow, throw or return NaN.
  Policy(const Config& config, Inference inference);

  void reset() { observation_.reset(); }  // before every RL episode

  // One control step: joint target [rad]. Throws if the inference fails or a target is not finite.
  JointArray step(const RobotState& state, const VelocityCommand& command);

 private:
  const Config config_;
  ObservationBuilder observation_;
  Inference inference_;
};

}  // namespace g1

#endif  // G1_POLICY_HPP
