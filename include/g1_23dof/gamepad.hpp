// The operator's input: the wireless remote of the G1, a 40-byte packet inside every LowState message. The simulator
// fills in the same packet, so there is only one input path.
// Layout from unitree_sdk2 example/g1/low_level/gamepad.hpp (BSD-3-Clause, (c) Unitree Robotics), see THIRD_PARTY.md:
//   bytes 0-1 header, 2-3 buttons (one bit each, little endian), then five little-endian floats: lx, rx, ry, l2, ly.
// The Unitree phone app does not use this packet: its sticks and buttons do not appear here.
#ifndef G1_GAMEPAD_HPP
#define G1_GAMEPAD_HPP

#include <array>
#include <cstdint>

#include "g1_23dof/types.hpp"

namespace g1 {

inline constexpr const char* kGamepadHelp =
    "gamepad: L2 + Up FixStand | R1 + X RL | Select exit | L2 + F1 + B the robot's own emergency stop\n"
    "         left stick forward: vx | right stick left / right: wz";

enum class Button { R1, L1, Start, Select, R2, L2, F1, F2, A, B, X, Y, Up, Right, Down, Left };  // = bit number

struct Gamepad {
  std::uint16_t buttons = 0;
  float lx = 0, ly = 0;  // left stick, right and up positive, -1 .. 1
  float rx = 0, ry = 0;  // right stick
  float l2 = 0;          // analog trigger
  bool pressed(Button button) const { return ((buttons >> static_cast<int>(button)) & 1) != 0; }
};

Gamepad decode_gamepad(const std::array<std::uint8_t, 40>& packet);

// What the operator wants in one control cycle.
struct Requests {
  bool fixstand = false, rl = false;  // activations
  bool exit = false;                  // always wins over activations
};

// The button mapping of unitree_rl_lab (deploy/robots/g1_23dof) for FixStand and RL, Select = exit as in
// unitree_rl_gym. The emergency stop (L2 + F1 + B) is the robot's own: this program does not read it.
// Exit counts as long as it is held, so that nothing can be activated meanwhile.
bool exit_pressed(const Gamepad& pad);  // Select
// An activation counts once, when its second button goes down while the first one is held. `previous` is the gamepad
// in the cycle before. A button that stays down does not activate again.
bool fixstand_requested(const Gamepad& pad, const Gamepad& previous);  // L2 + Up
bool rl_requested(const Gamepad& pad, const Gamepad& previous);        // R1 + X

inline constexpr float kDeadzone = 0.01F;  // of the full deflection; value of the Unitree examples

// The stick positions as velocity command: full deflection is the end of the training range, in between proportional.
// Left stick forward = vx, right stick to the left = positive wz (turn left). vy is always 0.
VelocityCommand velocity_command(const Gamepad& pad, const std::array<double, 2>& vx_range,
                                 const std::array<double, 2>& wz_range);

}  // namespace g1

#endif  // G1_GAMEPAD_HPP
