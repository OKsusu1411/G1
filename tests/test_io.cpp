// Robot messages without a network: decoding, rejection, remembered events, encoding, own and foreign commands.
#include <cstring>
#include <limits>
#include <thread>

#include "check.hpp"
#include "command_publisher.hpp"
#include "gamepad.hpp"
#include "io.hpp"
#include "robot_message.hpp"

using namespace g1;

namespace {

template <class Change>
Reject after(Change&& change, bool sealed = true) {
  LowStateMsg message = robot_message(1);
  change(message);
  if (sealed) seal(message);
  RobotState state;
  state.gyro[0] = 999;
  const Reject result = decode(message, state);
  if (result != Reject::None) CHECK(state.gyro[0] == 999);  // a rejected message leaves no trace
  return result;
}

void wait_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

}  // namespace

int main() {
  const float nan = std::numeric_limits<float>::quiet_NaN();

  // ---- Decoding: every joint from its own slot, nothing from the unused ones
  LowStateMsg message = robot_message(42);
  for (std::size_t slot = 0; slot < kMotorSlots; ++slot) {
    message.motor_state()[slot].q(static_cast<float>(slot));
    message.motor_state()[slot].dq(100 + static_cast<float>(slot));
  }
  message.imu_state().gyroscope() = {1, 2, 3};
  seal(message);
  RobotState state;
  CHECK(decode(message, state) == Reject::None);
  CHECK(state.gyro[2] == 3);
  for (int i = 0; i < kJoints; ++i) {
    CHECK(state.q[i] == static_cast<float>(kJointSlots[i]));
    CHECK(state.dq[i] == static_cast<float>(100 + kJointSlots[i]));
  }

  // ---- Rejection
  CHECK(after([](auto&) {}) == Reject::None);
  CHECK(after([](auto& m) { m.tick(2); }, false) == Reject::Crc);
  CHECK(after([](auto& m) { m.mode_machine(4); }) == Reject::None);  // not checked, see decode()
  CHECK(after([](auto& m) { m.mode_pr(1); }) == Reject::None);
  CHECK(after([&](auto& m) { m.motor_state()[34].dq(nan); }) == Reject::NotFinite);  // also in an unused slot
  CHECK(after([&](auto& m) { m.imu_state().gyroscope()[1] = nan; }) == Reject::NotFinite);
  CHECK(after([&](auto& m) { m.imu_state().quaternion()[0] = nan; }) == Reject::NotFinite);
  CHECK(after([](auto& m) { m.imu_state().quaternion() = {0, 0, 0, 0}; }) == Reject::Quaternion);
  CHECK(after([](auto& m) { m.imu_state().quaternion() = {1.2F, 0, 0, 0}; }) == Reject::Quaternion);

  // ---- Events between two reads are remembered, and cleared by the read
  StateReader reader;
  CHECK(reader.read().received_ns == 0);
  JointArray pose{};
  pose[4] = 7;
  const LowStateMsg good = robot_message(7, pose);
  LowStateMsg corrupt = good;
  corrupt.mode_machine(9);  // a value of a rejected message is not taken over
  corrupt.crc(corrupt.crc() ^ 1U);
  reader.receive(good);
  StateSnapshot snapshot = reader.read();
  CHECK(snapshot.state.q[4] == 7 && snapshot.received_ns != 0 && snapshot.mode_machine == kRobotModeMachine);

  // A rejected message is dropped: the sample and its time stay those of the last valid message
  reader.receive(corrupt);
  const StateSnapshot after_reject = reader.read();
  CHECK(after_reject.state.q[4] == 7 && after_reject.received_ns == snapshot.received_ns &&
        after_reject.mode_machine == kRobotModeMachine);

  wait_ms(25);
  reader.receive(good);
  reader.receive(good);
  snapshot = reader.read();
  CHECK(snapshot.longest_gap_ns >= 25'000'000 && snapshot.longest_gap_ns < 500'000'000);
  CHECK(reader.read().longest_gap_ns == 0);

  // ---- Gamepad: the newest packet, and stop and exit also if they were pressed only between two reads
  const auto with_gamepad = [&](const std::array<std::uint8_t, 40>& packet) {
    LowStateMsg changed = good;
    changed.wireless_remote() = packet;
    seal(changed);
    return changed;
  };
  reader.receive(with_gamepad(gamepad_packet({Button::X}, 0.5F, -0.25F)));
  snapshot = reader.read();
  CHECK(snapshot.gamepad.pressed(Button::X) && snapshot.gamepad.ly == 0.5F && snapshot.gamepad.rx == -0.25F);
  CHECK(!snapshot.stop_pressed && !snapshot.exit_pressed);
  LowStateMsg damaged = with_gamepad(gamepad_packet({Button::L2, Button::F1, Button::B}));
  damaged.wireless_remote()[20] ^= 1U;  // the packet is part of the CRC
  reader.receive(damaged);
  CHECK(!reader.read().stop_pressed && reader.read().gamepad.ly == 0.5F);

  const LowStateMsg stop = with_gamepad(gamepad_packet({Button::L2, Button::F1, Button::B}));
  const LowStateMsg exit = with_gamepad(gamepad_packet({Button::Select}));
  for (const auto& [pressed, flag] : {std::pair{&stop, &StateSnapshot::stop_pressed}, std::pair{&exit, &StateSnapshot::exit_pressed}}) {
    reader.receive(*pressed);
    reader.receive(good);
    CHECK(reader.peek().*flag && reader.peek().*flag);  // a look does not take it away
    CHECK(reader.read().*flag);                         // a short press
    CHECK(!(reader.read().*flag));
    reader.receive(*pressed);
    CHECK(reader.read().*flag && reader.read().*flag);  // held
    reader.receive(good);
    CHECK(!(reader.read().*flag));  // released
  }
  reader.receive(stop);
  CHECK(!reader.peek().exit_pressed);
  reader.read();
  reader.receive(exit);
  CHECK(!reader.read().stop_pressed);

  // ---- LowCmd: 23 joints in mode 1 with dq = tau = 0, the 12 other slots zero
  JointArray q{}, kp{}, kd{};
  for (int i = 0; i < kJoints; ++i) {
    const auto v = static_cast<float>(i + 1);
    q[i] = v;
    kp[i] = 200 + v;
    kd[i] = 300 + v;
  }
  constexpr std::uint8_t kReported = 7;  // any value the robot reports goes back unchanged
  const LowCmdMsg sent = position_command(kReported, q, kp, kd);
  const LowCmdMsg passive = passive_command(kReported);
  for (const LowCmdMsg* command : {&sent, &passive}) {
    CHECK(command->mode_machine() == kReported && command->mode_pr() == 0 && command->crc() == message_crc(*command));
    int used = 0;
    for (int slot = 0; slot < kMotorSlots; ++slot) {
      const auto& motor = command->motor_cmd()[static_cast<std::size_t>(slot)];
      int joint = -1;
      for (int i = 0; i < kJoints; ++i) joint = kJointSlots[i] == slot ? i : joint;
      used += joint >= 0 ? 1 : 0;
      if (joint < 0) {
        CHECK(motor.mode() == 0 && motor.q() == 0 && motor.dq() == 0 && motor.kp() == 0 && motor.kd() == 0 &&
              motor.tau() == 0 && motor.reserve() == 0);
      } else if (command == &sent) {
        const auto v = static_cast<float>(joint + 1);
        CHECK(motor.mode() == 1 && motor.q() == v && motor.kp() == 200 + v && motor.kd() == 300 + v &&
              motor.dq() == 0 && motor.tau() == 0);
      } else {  // damping only
        CHECK(motor.mode() == 1 && motor.q() == 0 && motor.kp() == 0 && motor.kd() == 3 && motor.dq() == 0 &&
              motor.tau() == 0);
      }
    }
    CHECK(used == 23);
  }

  // ---- Own commands are recognised, foreign ones are not
  open_simulation_network();
  auto& publisher = *new CommandPublisher;  // never destroyed, see command_publisher.hpp
  publisher.start();
  auto& monitor = *new unitree::robot::ChannelSubscriber<LowCmdMsg>(kLowCmdTopic);
  static std::atomic<float> newest{0};
  monitor.InitChannel([](const void* data) {
    newest = static_cast<const LowCmdMsg*>(data)->motor_cmd()[static_cast<std::size_t>(kJointSlots[0])].q();
  });
  wait_ms(100);
  CHECK(publisher.publish(sent));
  wait_ms(50);
  CHECK(newest == q[0]);
  publisher.receive(sent);
  CHECK(publisher.last_foreign_ns() == 0);

  JointArray other = q;
  for (int i = 0; i < 13; ++i) {
    other[0] = static_cast<float>(20 + i);
    publisher.publish(position_command(kRobotModeMachine, other, kp, kd));
  }
  wait_ms(50);
  CHECK(publisher.last_foreign_ns() == 0);
  publisher.receive(sent);  // the 14th newest message: too old to be ours
  CHECK(publisher.last_foreign_ns() != 0);

  std::printf("test_io: %d checks, %d failures\n", g_checks, g_failures);
  finish_process(g_failures == 0 ? 0 : 1);
}
