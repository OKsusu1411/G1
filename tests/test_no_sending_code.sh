#!/bin/bash
# The read-only g1_diagnostics contains no code that sends a motor command (no writer for LowCmd, nothing of our
# publisher, not our release of the motion service). The SDK's MotionSwitcherClient is one object file: CheckMode brings
# ReleaseMode and SelectMode along unused, so for those the source is searched instead.
build=$1
status=0
for program in g1_diagnostics; do
  symbols=$(nm -C "$build/$program") || { echo "FAIL: cannot read $program"; exit 1; }
  if grep -E 'ChannelPublisher<|DataWriter<unitree_hg::msg::dds_::LowCmd_>|g1::CommandPublisher|g1::passive_command|g1::position_command|g1::release_motion_service' <<<"$symbols"; then
    echo "FAIL: $program contains code that sends"
    status=1
  fi
done
# The same search must find something in the controller, otherwise it proves nothing.
symbols=$(nm -C "$build/g1_ctrl")
grep -qE 'g1::CommandPublisher' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
grep -qE 'DataWriter<unitree_hg::msg::dds_::LowCmd_>' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
grep -qE 'g1::release_motion_service' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
# Only authority_release.cpp releases the motion service; nothing selects a mode (control goes back by the operator).
source=$(dirname "$0")/..
calls=$(grep -rlE '\.ReleaseMode\(|->ReleaseMode\(' "$source/src" "$source/tools" "$source/include")
[ "$calls" = "$source/src/authority_release.cpp" ] || { echo "FAIL: ReleaseMode called in: $calls"; status=1; }
grep -rnE 'SelectMode\(' "$source/src" "$source/tools" "$source/include" && { echo "FAIL: a motion mode is selected"; status=1; }
[ $status = 0 ] && echo "test_no_sending_code: no sending code in g1_diagnostics, one ReleaseMode, no SelectMode"
exit $status
