#include "controller.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#include <chrono>
#include <exception>
#include <stdexcept>
#include <thread>
#include <utility>

namespace g1 {

int open_console(bool hardware) {
  struct stat output {};
  fstat(STDOUT_FILENO, &output);
  constexpr unsigned kFirstPseudoTerminal = 136, kLastPseudoTerminal = 143;  // Linux device numbers of /dev/pts/*
  const unsigned device = major(output.st_rdev);
  const bool pseudo_terminal =
      S_ISCHR(output.st_mode) && device >= kFirstPseudoTerminal && device <= kLastPseudoTerminal;
  if (pseudo_terminal || S_ISFIFO(output.st_mode)) {
    const int console = open("/proc/self/fd/1", O_WRONLY | O_NONBLOCK | O_NOCTTY);
    if (console >= 0) return console;
  }
  if (hardware) throw std::runtime_error("mode hw: standard output must be a terminal window, SSH or a pipe");
  return STDOUT_FILENO;
}

bool operator_confirms_hardware(std::istream& input, bool input_is_terminal) {
  std::string line;
  return input_is_terminal && std::getline(input, line) && line == "HARDWARE";
}

Controller::Controller(const Config& config, Policy::Inference inference)
    : config_(config),
      console_(open_console(config.hardware)),
      fsm_(config),
      policy_(config, std::move(inference)) {}

void Controller::start() {
  reader_.start();
  publisher_.start();

  // Long enough to hear the robot, the motion service and any other program that commands the motors. What LowState
  // looked like while the connection was being made does not count; the last 0.5 s must be free of faults. A stop or
  // exit counts during the whole time.
  const auto listen = [this] {
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    const StateSnapshot connecting = reader_.read();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    StateSnapshot robot = reader_.read();
    robot.stop_pressed |= connecting.stop_pressed;
    robot.exit_pressed |= connecting.exit_pressed;
    return robot;
  };
  StateSnapshot robot = listen();

  // Hardware mode: control is taken only when everything else is ready and the start checks pass, except the motion
  // service and foreign LowCmd: the service may send LowCmd itself until it is released. A stop or an exit ends the
  // release. Then the motion service is watched, and all checks are made again after another listen: by then every
  // foreign LowCmd must have stopped.
  if (config_.hardware) {
    const FsmInput checked = set_fsm(robot);
    fsm_.check_start(checked, false);
    const auto abort_requested = [this] {
      const StateSnapshot now = reader_.peek();  // the button flags stay set until the next read()
      return exit_requested_ || now.stop_pressed || now.exit_pressed;
    };
    released_mode_ = release_motion_service(abort_requested);
    const std::string line = released_mode_.empty() ? "g1_ctrl: motion service already released\n"
                                                    : "g1_ctrl: motion service released (was " + released_mode_ + ")\n";
    [[maybe_unused]] const ssize_t written = write(console_, line.data(), line.size());
    motion_service_.start();
    robot = listen();
  }
  previous_gamepad_ = robot.gamepad;  // a button pressed during the checks does not activate anything afterwards
  fsm_.start(set_fsm(robot));
}

void Controller::run() {
  using Clock = std::chrono::steady_clock;
  const std::chrono::duration<double> period_s(1 / config_.control_frequency_hz);
  const auto period = std::chrono::duration_cast<Clock::duration>(period_s);
  auto deadline = Clock::now();
  while (!fsm_.finished()) {
    deadline += period;
    run_cycle();
    ++cycles_;

    // 6. Wait until the next cycle.
    const auto now = Clock::now();
    if (now > deadline) {
      ++deadline_misses_;
      deadline = now;  // go on from here: lost cycles are not made up for with a burst of commands
    } else {
      std::this_thread::sleep_until(deadline);
    }
  }
}

// One cycle. The command is computed from the state read in this very cycle: no buffer between policy and robot.
void Controller::run_cycle() {
  // 1. Read robot state and gamepad; both come with LowState.
  const FsmInput input = set_fsm(reader_.read());
  previous_gamepad_ = input.robot.gamepad;

  // 2. Safety checks, then the operator's requests.
  fsm_.update(input);

  // 3. Compute the motor command. The joint target comes from the policy in RL and from the FSM in FixStand. Outside RL
  //    the memory of the policy is kept empty, as at the start of a training episode.
  JointArray q_target{};
  if (fsm_.mode() == Mode::RL) {
    q_target = run_policy(input.robot);  // a policy fault switches to Passive already in this cycle
  } else {
    policy_.reset();
    if (fsm_.mode() == Mode::FixStand) q_target = fsm_.fixstand_target(input.now_ns);
  }

  if (!fsm_.finished()) {  // after the end of the exit damping or a loss of authority nothing is sent
    // Passive damps; FixStand and RL hold their target with the training gains.
    const LowCmdMsg message = fsm_.mode() == Mode::Passive
                                  ? passive_command(input.robot.mode_machine)
                                  : position_command(input.robot.mode_machine, q_target, config_.joint_stiffness,
                                                     config_.joint_damping);

    // 4. The inference has taken time: may this command still be sent? This look removes nothing, so that the next
    //    cycle finds every event and reacts to it.
    const bool allowed = fsm_.may_publish(set_fsm(reader_.peek()));

    // 5. Publish. After a failed write the next cycle sends a new command.
    if (allowed && !publisher_.publish(message)) ++write_errors_;
  }
  print_messages();
}

FsmInput Controller::set_fsm(const StateSnapshot& robot) const {
  FsmInput input;
  input.robot = robot;
  input.requests.fixstand = fixstand_requested(robot.gamepad, previous_gamepad_);
  input.requests.rl = rl_requested(robot.gamepad, previous_gamepad_);
  input.requests.stop = robot.stop_pressed;
  input.requests.exit = robot.exit_pressed || exit_requested_;
  if (config_.hardware) input.authority = motion_service_.latest();
  input.last_foreign_ns = publisher_.last_foreign_ns();  // late, because a foreign command can come at any moment
  input.now_ns = now_ns();  // last: waiting for any of the above counts as age
  return input;
}

// Every error of ONNX Runtime and every unusable target ends here: the mode becomes Passive, so that this cycle already
// sends damping.
JointArray Controller::run_policy(const StateSnapshot& robot) {
  try {
    return policy_.step(robot.state, velocity_command(robot.gamepad, config_.vx_range, config_.wz_range));
  } catch (const std::exception& error) {
    fsm_.policy_fault(error.what());
    return {};
  }
}

void Controller::print_messages() {
  for (const auto& message : fsm_.take_events()) {
    const std::string line = "g1_ctrl: " + message + "\n";
    [[maybe_unused]] const ssize_t written = write(console_, line.data(), line.size());  // lost if nobody reads
  }
}

std::string Controller::return_control() {
  if (!fsm_.finished()) throw std::logic_error("return_control() while commands are still sent");
  if (fsm_.lost_authority()) return "control not returned: authority was lost";
  if (!config_.hardware) return "simulation: no control to return";
  if (released_mode_.empty()) return "control not returned: no motion mode was active at the start, the robot stays limp";
  // Authority can also change after the last cycle: asked again now, and a foreign LowCmd before the selection ends the
  // return.
  const FsmInput now = set_fsm(reader_.peek());
  const std::string rival = fsm_.authority_problem(now);
  if (!rival.empty()) throw std::runtime_error("authority lost after the last command (" + rival + "), nothing selected");
  return return_motion_service(released_mode_, [this, foreign_ns = now.last_foreign_ns] {
    return publisher_.last_foreign_ns() != foreign_ns;
  });
}

std::string Controller::report() const {
  return "cycles " + std::to_string(cycles_) + ", deadline misses " + std::to_string(deadline_misses_) +
         ", write errors " + std::to_string(write_errors_) + "\n";
}

}  // namespace g1
