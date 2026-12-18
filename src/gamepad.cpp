#include "gamepad.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace g1 {

constexpr float kDeadzone = 0.01F;  // of the full deflection; value of the Unitree examples

Gamepad decode_gamepad(const std::array<std::uint8_t, 40>& packet) {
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

// The emergency stop button of the Unitree remote arrives as L2 + F1 + B.
bool stop_pressed(const Gamepad& pad) {
  return pad.pressed(Button::L2) && pad.pressed(Button::F1) && pad.pressed(Button::B);
}

bool exit_pressed(const Gamepad& pad) { return pad.pressed(Button::Select); }

bool fixstand_requested(const Gamepad& pad, const Gamepad& previous) {
  return pad.pressed(Button::L2) && pad.pressed(Button::Up) && !previous.pressed(Button::Up);
}

bool rl_requested(const Gamepad& pad, const Gamepad& previous) {
  return pad.pressed(Button::R1) && pad.pressed(Button::X) && !previous.pressed(Button::X);
}

// `deflection` -1 .. 1 to range[0] .. 0 .. range[1]. With a range that begins at 0, a stick pulled back gives 0.
static float scale_to_range(float deflection, const std::array<double, 2>& range) {
  if (!std::isfinite(deflection) || std::fabs(deflection) < kDeadzone) return 0;
  const double limited = std::clamp(static_cast<double>(deflection), -1.0, 1.0);
  return static_cast<float>(limited > 0 ? limited * range[1] : -limited * range[0]);
}

VelocityCommand velocity_command(const Gamepad& pad, const std::array<double, 2>& vx_range,
                                 const std::array<double, 2>& wz_range) {
  return {scale_to_range(pad.ly, vx_range), 0, scale_to_range(-pad.rx, wz_range)};  // rx is positive to the right
}

}  // namespace g1
