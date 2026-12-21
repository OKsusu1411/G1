# Third-party code in this repository
| File here | Source | License | Local changes |
|---|---|---|---|
| `include/g1_23dof/gamepad.hpp`, `src/g1_23dof/gamepad.cpp` (packet layout, button order, deadzone) | github.com/unitreerobotics/unitree_sdk2, `example/g1/low_level/gamepad.hpp` | BSD-3-Clause, © Unitree Robotics (`licenses/unitree_sdk2.LICENSE`) | rewritten as one decoding function; no smoothing; button edges are found by comparing two packets |

Linked, not copied: unitree_sdk2 with CycloneDDS, ONNX Runtime, yaml-cpp. Versions: `docs/build.md`.
