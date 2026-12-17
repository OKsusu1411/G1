// Wireless remote of the G1: the 40-byte packet inside LowState.
// Layout from unitree_sdk2 example/g1/low_level/gamepad.hpp (BSD-3-Clause, (c) Unitree Robotics), see THIRD_PARTY.md:
//   bytes 0-1 header, 2-3 buttons (one bit each, little endian), then five little-endian floats: lx, rx, ry, l2, ly.
// The Unitree phone app does not use this packet: its sticks and buttons do not appear here.
#ifndef G1_GAMEPAD_HPP
#define G1_GAMEPAD_HPP

#include <array>
#include <cstdint>
#include <cstring>

namespace g1 {

enum class Button { R1, L1, Start, Select, R2, L2, F1, F2, A, B, X, Y, Up, Right, Down, Left };  // = bit number

struct Gamepad {
  std::uint16_t buttons = 0;
  float lx = 0, ly = 0;  // left stick, right and up positive, -1 .. 1
  float rx = 0, ry = 0;  // right stick
  float l2 = 0;          // analog trigger
  bool pressed(Button button) const { return ((buttons >> static_cast<int>(button)) & 1) != 0; }
};

inline Gamepad decode_gamepad(const std::array<std::uint8_t, 40>& packet) {
  Gamepad pad;
  pad.buttons = static_cast<std::uint16_t>(packet[2] | (packet[3] << 8));
  const auto axis = [&](std::size_t offset) {
    float value = 0;
    std::memcpy(&value, packet.data() + offset, sizeof value);
    return value;
  };
  pad.lx = axis(4);
  pad.rx = axis(8);
  pad.ry = axis(12);
  pad.l2 = axis(16);
  pad.ly = axis(20);
  return pad;
}

// L2 + B = stop, the only function the remote has in this program. unitree_rl_lab uses the same chord for Passive.
inline bool is_stop_chord(const Gamepad& pad) { return pad.pressed(Button::L2) && pad.pressed(Button::B); }

}  // namespace g1

#endif  // G1_GAMEPAD_HPP
