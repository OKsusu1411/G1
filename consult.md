# G1 IO 모드 비교 정리와 관측 주석 추가

## 결론

송신 시 소비한 상태와 새로 도착한 상태 사이의 `mode_machine` 및 `mode_pr` 비교만 제거합니다. `io.cpp` 안의 상수 선언에서 `constexpr`를 `const`로 바꿉니다. 정책 코드는 위상 계산을 포함한 기존 실행 로직을 유지하고 관측 항목 설명 주석을 추가합니다.

## 로직

- 송신 패킷의 `mode_machine`은 제어에 사용한 상태에서 복사하고 `mode_pr`은 명령에서 읽습니다. 송신 직전에는 그 상태의 나이를 확인합니다. 송신 활성화, 허용 모드, 좌표 범위, 슬롯 및 값 검증은 기존대로 수행합니다.
- `io.hpp`에서 YAML 생성자에 필요한 `YAML::Node` 전방 선언을 복구해 로거와 정책 빌드 오류를 해결합니다.
- 관측 항목별로 출처, 단위, 프레임 내 인덱스와 이력 조립 순서를 기록합니다. `policy_phase_period_s: 1.0`과 sin/cos 계산은 기존대로 사용합니다.

## 변경 코드

### `g1_control/lib/g1_23dof/io.hpp` 16–18행

YAML 생성자에 필요한 타입을 선언합니다.

```diff
--- a/g1_control/lib/g1_23dof/io.hpp
+++ b/g1_control/lib/g1_23dof/io.hpp
@@ -16,3 +16,3 @@
-// namespace YAML {
-// class Node;
-// }
+namespace YAML {
+class Node;
+}
```

### `g1_control/src/g1_23dof/io.cpp` 14–18행, 256–264행

상수와 송신 직전의 상태 검사만 수정합니다.

```diff
--- a/g1_control/src/g1_23dof/io.cpp
+++ b/g1_control/src/g1_23dof/io.cpp
@@ -14,5 +14,5 @@
-constexpr std::uint8_t mode_machine_23dof_mode10 = 10;
-constexpr std::chrono::milliseconds max_command_state_age(100);
-
-constexpr std::uint8_t mode_machine_23dof_rev1 = 4;
-constexpr std::uint8_t pitch_roll_mode = 0;           // 0: pr mode(joint space), 1: ab mode(motor space)
+const std::uint8_t mode_machine_23dof_mode10 = 10;
+const std::chrono::milliseconds max_command_state_age(100);
+
+const std::uint8_t mode_machine_23dof_rev1 = 4;
+const std::uint8_t pitch_roll_mode = 0;  // Pitch/roll joint coordinates.
@@ -256,7 +256,3 @@
-  {
-    std::lock_guard<std::mutex> lock(receive_mutex_);
-    if (std::chrono::steady_clock::now() - lowstate_received_ >= max_command_state_age ||
-        latest_lowstate_.mode_machine() != mode_machine ||
-        latest_lowstate_.mode_pr() != lowstate_.mode_pr()) {
-      return false;
-    }
+  // Check the age of the feedback used to compute this command.
+  if (std::chrono::steady_clock::now() - lowstate_received_ >= max_command_state_age) {
+    return false;
```

### `g1_control/src/g1_23dof/policy.cpp` 14–187행

출처·단위·인덱스·처리 방식을 코드 옆에 주석으로 추가합니다.

```diff
--- a/g1_control/src/g1_23dof/policy.cpp
+++ b/g1_control/src/g1_23dof/policy.cpp
@@ -13,0 +14 @@
+// Rotate world down into the pelvis frame using the w, x, y, z IMU quaternion.
@@ -77,0 +79 @@
+  // ONNX packs the arm group, including the waist in the default YAML, before the leg group.
@@ -97,0 +100 @@
+  // Each frame starts with gyro, gravity, velocity command and two phase values.
@@ -131,0 +135 @@
+// Clear the phase, prior action and history before collecting a new sequence.
@@ -139,0 +144 @@
+// Build one input from the current LowState and the stored per-agent observation histories.
@@ -143,0 +149 @@
+  // Both agents receive the same sin/cos pair. The phase advances once per policy step.
@@ -144,0 +151,4 @@
+  // Per-frame common offsets [0, 3) are pelvis IMU angular velocity in rad/s.
+  // [3, 6) holds unit gravity in pelvis coordinates from the same LowState.
+  // [6, 9) holds the YAML command vx, vy in m/s and yaw rate in rad/s.
+  // [9, 11) holds sin and cos of the phase set by policy_phase_period_s.
@@ -148,0 +159,2 @@
+  // Default input ranges are arm [0, 264) and leg [264, 546).
+  // Each agent contains its current frame first, then stored frames from oldest to newest.
@@ -153,0 +166 @@
+    // N is the number of joints in this agent. Read q and dq in YAML policy_joint_order.
@@ -156,0 +170 @@
+      // [11, 11 + N) is LowState joint position relative to natural_joint_pos in rad.
@@ -157,0 +172 @@
+      // [11 + N, 11 + 2N) is LowState joint velocity in rad/s, in policy_joint_order.
@@ -158,0 +174 @@
+      // [11 + 2N, 11 + 3N) is the previous unscaled ONNX action in the same agent order.
@@ -166,0 +183 @@
+    // Append old frames before saving the current frame for the next inference.
@@ -177,0 +195 @@
+// Keep raw actions for observation history and reorder a copy for joint-space PD.
```
