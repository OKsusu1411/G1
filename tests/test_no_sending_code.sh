#!/bin/bash
# The read-only g1_diagnostics contains no code that sends a motor command (no writer for LowCmd, nothing of our
# publisher). The release of the motion service is in g1_base (authority.cpp) and so in g1_diagnostics too, unused, like
# the SDK's ReleaseMode and SelectMode that come with CheckMode. For those the source is searched for calls instead.
build=$1
status=0
for program in g1_diagnostics; do
  symbols=$(nm -C "$build/$program") || { echo "FAIL: cannot read $program"; exit 1; }
  if grep -E 'ChannelPublisher<|DataWriter<unitree_hg::msg::dds_::LowCmd_>|g1::CommandPublisher|g1::passive_command|g1::position_command' <<<"$symbols"; then
    echo "FAIL: $program contains code that sends"
    status=1
  fi
done
# The same search must find something in the controller, otherwise it proves nothing.
symbols=$(nm -C "$build/g1_ctrl")
grep -qE 'g1::CommandPublisher' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
grep -qE 'DataWriter<unitree_hg::msg::dds_::LowCmd_>' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
# ReleaseMode once, in authority.cpp; release_motion_service (defined there) only from the controller; nothing selects a mode (control
# goes back by the operator).
source=$(dirname "$0")/..
calls=$(grep -rnoE 'ReleaseMode[[:space:]]*\(' "$source/src" "$source/tools" "$source/include" | cut -d: -f1)
[ "$calls" = "$source/src/authority.cpp" ] || { echo "FAIL: ReleaseMode not exactly once, in: $calls"; status=1; }
found=$(grep -rnoE 'release_motion_service[[:space:]]*\(' "$source/src" "$source/tools" | cut -d: -f1 | sort | tr '\n' ' ')
[ "$found" = "$source/src/authority.cpp $source/src/controller.cpp " ] || {  # the definition, the one call
  echo "FAIL: release_motion_service not exactly defined once and called once: $found"; status=1; }
grep -rnE 'SelectMode[[:space:]]*\(' "$source/src" "$source/tools" "$source/include" && { echo "FAIL: a motion mode is selected"; status=1; }
[ $status = 0 ] && echo "test_no_sending_code: no sending code in g1_diagnostics, one ReleaseMode, no SelectMode"
exit $status
