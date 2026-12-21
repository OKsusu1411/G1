#!/bin/bash
# The read-only g1_diagnostics contains no code that sends a motor command (no function, vtable or typeinfo of a LowCmd
# writer of the DDS or SDK templates, nothing of our publisher; the empty writer pointer of a receive-only SDK channel
# is no such code). Neither does g1_base: io.cpp, with StateReader and the sending
# side, is only in g1_control; g1_diagnostics uses the inline receiving functions of io.hpp, whatever else it uses of
# g1_base. Release and return of the motion service are in g1_base (authority.cpp) and so in g1_diagnostics too,
# unused, like the SDK's ReleaseMode and SelectMode that come with CheckMode. For those the source is searched for
# calls.
build=$1
status=0
for program in g1_diagnostics libg1_base.a; do
  symbols=$(nm -C "$build/$program") || { echo "FAIL: cannot read $program"; exit 1; }
  if grep -E 'ChannelPublisher<|(DataWriter|DdsWriter)<unitree_hg::msg::dds_::LowCmd_(, [^<>]*)?>(::|$)|g1::CommandPublisher|g1::passive_command|g1::position_command' <<<"$symbols"; then
    echo "FAIL: $program contains code that sends"
    status=1
  fi
done
# The same search must find something in the controller, otherwise it proves nothing.
symbols=$(nm -C "$build/g1_ctrl")
grep -qE 'g1::CommandPublisher' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
grep -qE 'DataWriter<unitree_hg::msg::dds_::LowCmd_>::' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
grep -qE 'DataWriter<unitree_hg::msg::dds_::LowCmd_, [^<>]*>::' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
grep -qE 'DdsWriter<unitree_hg::msg::dds_::LowCmd_>::' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
# Calls that change the robot's own controller: each exactly once, in authority.cpp. No other locomotion command (the
# robot is given back in damping only). The two functions around them: defined there, called once from the controller.
source=$(dirname "$0")/..
for call in ReleaseMode SelectMode Damp; do
  found=$(grep -rnoE "(\\.|->)$call[[:space:]]*\\(" "$source/src" "$source/tools" "$source/include" | cut -d: -f1)
  [ "$found" = "$source/src/g1_23dof/authority.cpp" ] || { echo "FAIL: $call not exactly once, in: $found"; status=1; }
done
# Every command of the SDK's LocoClient except Damp and the queries (Get...), read from its header.
loco_header=$(sed -n 's/^UNITREE_SDK2_DIR:PATH=//p' "$build/CMakeCache.txt")/include/unitree/robot/g1/loco/g1_loco_client.hpp
commands=$(grep -oE '^  int32_t [A-Za-z]+\(' "$loco_header" | sed -E 's/  int32_t ([A-Za-z]+)\(/\1/' | grep -vE '^(Damp|Get.*)$' | paste -sd'|')
[ -n "$commands" ] && grep -q 'BalanceStand' <<<"$commands" || { echo "FAIL: cannot read the LocoClient commands"; status=1; }
grep -rnE "(\\.|->)($commands)[[:space:]]*\\(" "$source/src" "$source/tools" "$source/include" && {
  echo "FAIL: another locomotion command"; status=1; }
for function in release_motion_service return_motion_service; do
  found=$(grep -rnoE "$function[[:space:]]*\\(" "$source/src" "$source/tools" | cut -d: -f1 | sort | tr '\n' ' ')
  [ "$found" = "$source/src/g1_23dof/authority.cpp $source/src/g1_23dof/controller.cpp " ] || {  # the definition, the one call
    echo "FAIL: $function not exactly defined once and called once: $found"; status=1; }
done
# main() gives control back after the control loop, once.
run_line=$(grep -n 'controller\.run();' "$source/src/g1_23dof/main.cpp" | cut -d: -f1)
return_line=$(grep -noE 'return_control[[:space:]]*\(' "$source/src/g1_23dof/main.cpp" | cut -d: -f1)  # one line per call
[ -n "$run_line" ] && [ "$(wc -w <<<"$return_line")" = 1 ] && [ "$return_line" -gt "$run_line" ] || {
  echo "FAIL: main() does not call return_control() once after run()"; status=1; }
[ $status = 0 ] && echo "test_no_sending_code: no sending code in g1_diagnostics and g1_base; ReleaseMode, SelectMode, Damp once each"
exit $status
