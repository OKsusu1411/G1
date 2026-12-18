// The gamepad as pure functions: packet layout, button mapping, rising edges, sticks to velocity command.
#include <cmath>
#include <cstring>
#include <limits>

#include "check.hpp"
#include "config.hpp"
#include "gamepad.hpp"

using namespace g1;

namespace {

Gamepad holding(std::initializer_list<Button> buttons) {
  Gamepad pad;
  for (Button button : buttons) pad.buttons = static_cast<std::uint16_t>(pad.buttons | (1U << static_cast<int>(button)));
  return pad;
}

}  // namespace

int main() {
  // ---- Packet. Byte and bit of every button as in the union of the Unitree example, written out here independently
  struct Place {
    Button button;
    std::size_t byte;
    std::uint8_t bit;
  };
  const Place places[] = {{Button::R1, 2, 0x01}, {Button::L1, 2, 0x02}, {Button::Start, 2, 0x04}, {Button::Select, 2, 0x08},
                          {Button::R2, 2, 0x10}, {Button::L2, 2, 0x20}, {Button::F1, 2, 0x40},    {Button::F2, 2, 0x80},
                          {Button::A, 3, 0x01},  {Button::B, 3, 0x02},  {Button::X, 3, 0x04},     {Button::Y, 3, 0x08},
                          {Button::Up, 3, 0x10}, {Button::Right, 3, 0x20}, {Button::Down, 3, 0x40}, {Button::Left, 3, 0x80}};
  for (const Place& place : places) {
    std::array<std::uint8_t, 40> packet{};
    packet[place.byte] = place.bit;
    const Gamepad pad = decode_gamepad(packet);
    for (const Place& other : places) CHECK(pad.pressed(other.button) == (other.button == place.button));
  }
  std::array<std::uint8_t, 40> packet{};
  const float axes[5] = {0.1F, 0.2F, 0.3F, 0.4F, 0.5F};
  std::memcpy(packet.data() + 4, axes, sizeof axes);
  packet[0] = packet[1] = packet[24] = packet[39] = 0xFF;  // header and unused bytes
  const Gamepad sticks = decode_gamepad(packet);
  CHECK(sticks.lx == 0.1F && sticks.rx == 0.2F && sticks.ry == 0.3F && sticks.l2 == 0.4F && sticks.ly == 0.5F);
  CHECK(sticks.buttons == 0);

  // ---- Mapping: every combination of up to three buttons does what its chords say, and nothing else
  const Gamepad released;
  for (int a = 0; a < 16; ++a) {
    for (int b = a; b < 16; ++b) {
      for (int c = b; c < 16; ++c) {
        const Gamepad pad = holding({static_cast<Button>(a), static_cast<Button>(b), static_cast<Button>(c)});
        const auto has = [&](int button) { return a == button || b == button || c == button; };
        CHECK(stop_pressed(pad) == (has(5) && has(6) && has(9)));        // L2 + F1 + B
        CHECK(exit_pressed(pad) == has(3));                             // Select
        CHECK(fixstand_requested(pad, released) == (has(5) && has(12)));  // L2 + Up
        CHECK(rl_requested(pad, released) == (has(0) && has(10)));        // R1 + X
      }
    }
  }
  CHECK(!stop_pressed(holding({Button::L2, Button::B})));  // the old stop chord does nothing any more
  const Gamepad debug_mode = holding({Button::L2, Button::R2});  // belongs to the robot's own software
  CHECK(!stop_pressed(debug_mode) && !exit_pressed(debug_mode) && !fixstand_requested(debug_mode, released) &&
        !rl_requested(debug_mode, released));

  // ---- Activations: only when the second button goes down while the first is held
  const Gamepad l2 = holding({Button::L2}), up = holding({Button::Up}), l2_up = holding({Button::L2, Button::Up});
  const Gamepad r1 = holding({Button::R1}), x = holding({Button::X}), r1_x = holding({Button::R1, Button::X});
  CHECK(fixstand_requested(l2_up, l2) && !fixstand_requested(l2_up, l2_up) && !fixstand_requested(l2_up, up));
  CHECK(rl_requested(r1_x, r1) && !rl_requested(r1_x, r1_x) && !rl_requested(r1_x, x));
  CHECK(!fixstand_requested(released, l2_up) && !rl_requested(released, r1_x));

  // ---- Sticks: proportional in the training range, forward and left positive
  const Config config = load_config(SOURCE_DIR "/config/g1_23dof.yaml");
  const auto velocity = [&](float ly, float rx) {
    Gamepad pad;
    pad.ly = ly;
    pad.rx = rx;
    pad.lx = pad.ry = pad.l2 = 0.7F;  // not used
    const VelocityCommand command = velocity_command(pad, config.vx_range, config.wz_range);
    CHECK(command.vy == 0);
    return command;
  };
  CHECK(velocity(0, 0).vx == 0 && velocity(0, 0).wz == 0);
  for (float part : {0.02F, 0.25F, 0.5F, 1.0F}) {
    CHECK_NEAR(velocity(part, 0).vx, 1.5 * part, 1e-6);
    CHECK(velocity(-part, 0).vx == 0);  // the policy has not been trained to walk backwards
    CHECK_NEAR(velocity(0, part).wz, -part, 1e-6);  // right
    CHECK_NEAR(velocity(0, -part).wz, part, 1e-6);  // left
    CHECK(velocity(part, 0).wz == 0 && velocity(0, part).vx == 0);
  }
  const VelocityCommand both_ways = velocity_command(Gamepad{0, 0, -0.5F, 0, 0, 0}, {-0.4, 1.5}, {-1, 1});
  CHECK_NEAR(both_ways.vx, -0.2, 1e-6);  // another range: each side has its own scale
  CHECK(velocity(0.0099F, -0.0099F).vx == 0 && velocity(0.0099F, -0.0099F).wz == 0);  // deadzone
  CHECK(velocity(0.0101F, 0).vx > 0);
  CHECK(velocity(1.2F, 0).vx == 1.5F && velocity(0, 1.2F).wz == -1 && velocity(0, -1.2F).wz == 1);  // never outside
  const float inf = std::numeric_limits<float>::infinity();
  for (float broken : {NAN, inf, -inf}) CHECK(velocity(broken, broken).vx == 0 && velocity(broken, broken).wz == 0);
  return test_result("test_gamepad");
}
