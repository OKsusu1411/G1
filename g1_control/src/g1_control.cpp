#include "io.hpp"
#include "policy.hpp"
#include "yaml_handler.hpp"

#include <chrono>
#include <cstdio>
#include <exception>
#include <future>
#include <optional>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {

const char default_config_path[] = "config/g1_23dof_cfg.yaml";
const bool checkpoint_matches_training = false;
using Clock = std::chrono::steady_clock;

struct ControlState {
  std::optional<g1::PolicyAction> held_action;
  int ticks_until_policy = 0;
  Clock::time_point last_feedback{};
};

void reset_control(ControlState& state, g1::ObservationBuilder& builder) {
  state = {};
  builder.reset();
}

void control_tick(const YAML::Node& config, g1::Io& io, g1::ObservationBuilder& builder,
                  g1::OnnxRunner& runner, ControlState& control, int decimation,
                  bool publish_motor_commands) {
  const bool fresh = io.update();
  const auto now = Clock::now();
  const std::chrono::milliseconds reset_gap(100);
  if (control.last_feedback != Clock::time_point{} && now - control.last_feedback >= reset_gap) {
    reset_control(control, builder);
  }
  if (control.ticks_until_policy > 0) {
    --control.ticks_until_policy;
  }
  if (!fresh) {
    return;
  }

  const auto* state = io.get_joint_state();
  if (state == nullptr) {
    reset_control(control, builder);
    return;
  }
  control.last_feedback = now;
  if (control.ticks_until_policy == 0) {
    auto& observations = builder.step(*state, io.get_quaternion(), io.get_gyroscope());
    control.held_action = builder.commit_action(runner.run(observations));
    control.ticks_until_policy = decimation;
  }
  const auto command = g1::make_pd_command(config, *control.held_action, *state);
  if (publish_motor_commands && !io.write_motor_command(command)) {
    throw std::runtime_error("Motor command was rejected or could not be published");
  }
}

void run_control(const YAML::Node& config, g1::Io& io, g1::ObservationBuilder& builder,
                 g1::OnnxRunner& runner, const g1::ControlTiming& timing,
                 bool publish_motor_commands) {
  ControlState state;
  auto deadline = Clock::now();
  while (true) {
    control_tick(config, io, builder, runner, state, timing.policy_decimation, publish_motor_commands);
    deadline += timing.control_period;
    const auto now = Clock::now();
    if (deadline <= now) {
      deadline = now + timing.control_period;
    }
    std::this_thread::sleep_until(deadline);
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 2) {
    std::fprintf(stderr, "Usage: %s [config.yaml]\n", argv[0]);
    return 2;
  }
  const char* config_path = argc == 2 ? argv[1] : default_config_path;
  try {
    const YAML::Node config = YAML::LoadFile(config_path);
    const bool publish_motor_commands = load_setting<bool>(config, "publish_motor_commands");
    if (publish_motor_commands && !checkpoint_matches_training) {
      throw std::runtime_error("Confirm this checkpoint against its training observation and action before publishing");
    }

    const auto timing = g1::load_control_timing(config);
    g1::OnnxRunner runner(config);
    g1::ObservationBuilder builder(config, runner.input_width());
    std::vector<float> warmup(runner.input_width());
    (void)runner.run(warmup);
    (void)g1::make_pd_command(config, g1::PolicyAction{}, g1::JointState{});

    g1::Io io(config);
    // This launch mode starts a control thread and propagates its exceptions through get().
    std::async(std::launch::async, [&] {
      run_control(config, io, builder, runner, timing, publish_motor_commands);
    }).get();
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s: %s\n", config_path, error.what());
    return 1;
  }
  return 0;
}
