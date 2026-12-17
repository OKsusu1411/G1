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
  state.tick = 999;
  const Reject result = decode(message, state);
  if (result != Reject::None) CHECK(state.tick == 999);  // a rejected message leaves no trace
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
    message.motor_state()[slot].tau_est(200 + static_cast<float>(slot));
  }
  message.imu_state().gyroscope() = {1, 2, 3};
  seal(message);
  RobotState state;
  CHECK(decode(message, state) == Reject::None);
  CHECK(state.tick == 42 && state.gyro[2] == 3);
  for (int i = 0; i < kJoints; ++i) {
    CHECK(state.q[i] == static_cast<float>(kJointSlots[i]));
    CHECK(state.dq[i] == static_cast<float>(100 + kJointSlots[i]));
  }

  // ---- Rejection
  CHECK(after([](auto&) {}) == Reject::None);
  CHECK(after([](auto& m) { m.tick(2); }, false) == Reject::Crc);
  CHECK(after([](auto& m) { m.mode_machine(4); }) == Reject::ModeMachine);
  CHECK(after([](auto& m) { m.mode_pr(1); }) == Reject::ModePr);
  CHECK(after([&](auto& m) { m.motor_state()[34].dq(nan); }) == Reject::NotFinite);  // also in an unused slot
  CHECK(after([&](auto& m) { m.imu_state().gyroscope()[1] = nan; }) == Reject::NotFinite);
  CHECK(after([&](auto& m) { m.imu_state().quaternion()[0] = nan; }) == Reject::NotFinite);
  CHECK(after([](auto& m) { m.imu_state().quaternion() = {0, 0, 0, 0}; }) == Reject::Quaternion);
  CHECK(after([](auto& m) { m.imu_state().quaternion() = {1.2F, 0, 0, 0}; }) == Reject::Quaternion);

  // ---- Events between two reads are remembered, and cleared by the read
  StateReader reader;
  CHECK(reader.read().received_ns == 0);
  const LowStateMsg good = robot_message(7);
  LowStateMsg corrupt = good;
  corrupt.crc(corrupt.crc() ^ 1U);
  reader.receive(good);
  for (int i = 0; i < 3; ++i) reader.receive(corrupt);
  reader.receive(good);
  StateSnapshot snapshot = reader.read();
  CHECK(snapshot.reject_streak == 3 && snapshot.last_reject == Reject::Crc && !snapshot.wrong_mode);
  CHECK(snapshot.state.tick == 7 && snapshot.received_ns != 0);
  CHECK(reader.read().reject_streak == 0);

  reader.receive(corrupt);  // a streak that goes on over a read keeps counting
  reader.receive(corrupt);
  CHECK(reader.read().reject_streak == 2);
  reader.receive(corrupt);
  CHECK(reader.read().reject_streak == 3);
  reader.receive(good);
  reader.read();

  LowStateMsg other_robot = good;
  other_robot.mode_machine(4);
  seal(other_robot);
  reader.receive(other_robot);
  reader.receive(good);
  CHECK(reader.read().wrong_mode);
  CHECK(!reader.read().wrong_mode);

  wait_ms(25);
  reader.receive(good);
  reader.receive(good);
  snapshot = reader.read();
  CHECK(snapshot.longest_gap_ns >= 25'000'000 && snapshot.longest_gap_ns < 500'000'000);
  CHECK(reader.read().longest_gap_ns == 0);

  LowStateMsg chord = good;
  chord.wireless_remote()[2] = 1U << 5;  // L2
  chord.wireless_remote()[3] = 1U << 1;  // B
  seal(chord);
  reader.receive(chord);
  reader.receive(good);
  CHECK(reader.read().stop_chord);  // a short press
  CHECK(!reader.read().stop_chord);
  reader.receive(chord);
  CHECK(reader.read().stop_chord && reader.read().stop_chord);  // held
  reader.receive(good);
  reader.read();
  snapshot = reader.read();
  CHECK(snapshot.counters.accepted == 10 && snapshot.counters.rejected_total() == 7);

  // ---- Remote
  std::array<std::uint8_t, 40> packet{};
  packet[2] = 0x20;
  CHECK(decode_gamepad(packet).pressed(Button::L2) && !is_stop_chord(decode_gamepad(packet)));
  packet[2] = 0;
  packet[3] = 0x02;
  CHECK(decode_gamepad(packet).pressed(Button::B) && !is_stop_chord(decode_gamepad(packet)));
  const float axes[5] = {0.1F, 0.2F, 0.3F, 0.4F, 0.5F};
  std::memcpy(packet.data() + 4, axes, sizeof axes);
  const Gamepad pad = decode_gamepad(packet);
  CHECK(pad.lx == 0.1F && pad.rx == 0.2F && pad.ry == 0.3F && pad.l2 == 0.4F && pad.ly == 0.5F);

  // ---- Encoding: 23 joints in mode 1, the 12 other slots zero
  JointCommand command;
  for (int i = 0; i < kJoints; ++i) {
    const auto v = static_cast<float>(i + 1);
    command.q[i] = v;
    command.dq[i] = 100 + v;
    command.kp[i] = 200 + v;
    command.kd[i] = 300 + v;
    command.tau[i] = 400 + v;
  }
  const LowCmdMsg sent = encode(command);
  CHECK(sent.mode_machine() == 10 && sent.mode_pr() == 0 && sent.crc() == message_crc(sent));
  int used = 0;
  for (int slot = 0; slot < kMotorSlots; ++slot) {
    const auto& motor = sent.motor_cmd()[static_cast<std::size_t>(slot)];
    int joint = -1;
    for (int i = 0; i < kJoints; ++i) joint = kJointSlots[i] == slot ? i : joint;
    const auto v = static_cast<float>(joint + 1);
    used += joint >= 0 ? 1 : 0;
    const bool right = joint < 0 ? motor.mode() == 0 && motor.q() == 0 && motor.dq() == 0 && motor.kp() == 0 &&
                                       motor.kd() == 0 && motor.tau() == 0 && motor.reserve() == 0
                                 : motor.mode() == 1 && motor.q() == v && motor.dq() == 100 + v && motor.kp() == 200 + v &&
                                       motor.kd() == 300 + v && motor.tau() == 400 + v;
    CHECK(right);
  }
  CHECK(used == 23);

  // ---- Own commands are recognised, foreign ones are not; an expired command is not sent
  open_simulation_network();
  const auto valid = [] { return true; };
  auto& publisher = *new CommandPublisher;  // never destroyed, see command_publisher.hpp
  publisher.start();
  auto& monitor = *new unitree::robot::ChannelSubscriber<LowCmdMsg>(kLowCmdTopic);
  constexpr float kMustNotBeSent = 77;
  static std::atomic<float> newest{0};
  static std::atomic<bool> wrong_one_sent{false};
  monitor.InitChannel([](const void* data) {
    newest = static_cast<const LowCmdMsg*>(data)->motor_cmd()[static_cast<std::size_t>(kJointSlots[0])].q();
    if (newest == kMustNotBeSent) wrong_one_sent = true;
  });
  wait_ms(100);
  CHECK(publisher.publish(command, 0, valid) == SendResult::Sent);
  wait_ms(50);
  CHECK(newest == command.q[0]);
  publisher.receive(sent);
  CHECK(publisher.last_foreign_ns() == 0);

  JointCommand late = command;
  late.q[0] = kMustNotBeSent;
  CHECK(publisher.publish(late, 0, [] { return false; }) == SendResult::NotValid);
  late.q[0] = 9;
  CHECK(publisher.publish(late, 0, valid) == SendResult::Sent);
  for (int i = 0; i < 12; ++i) {
    late.q[0] = static_cast<float>(20 + i);
    publisher.publish(late, 0, valid);
  }
  wait_ms(50);
  CHECK(publisher.last_foreign_ns() == 0);
  publisher.receive(sent);  // the 14th newest message: too old to be ours
  const std::int64_t foreign = publisher.last_foreign_ns();
  CHECK(foreign != 0);
  late.q[0] = kMustNotBeSent;
  CHECK(publisher.publish(late, 0, valid) == SendResult::ForeignCommand);  // decided before the foreign command came
  late.q[0] = 78;
  CHECK(publisher.publish(late, foreign, valid) == SendResult::Sent);
  for (int i = 0; i < 100 && newest != 78; ++i) wait_ms(10);
  CHECK(newest == 78 && !wrong_one_sent);  // the last one has arrived, so nothing is still on the way

  std::printf("test_io: %d checks, %d failures\n", g_checks, g_failures);
  finish_process(g_failures == 0 ? 0 : 1);
}
