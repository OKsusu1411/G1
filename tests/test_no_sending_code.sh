#!/bin/bash
# The read-only programs contain no code that sends a motor command: no writer for LowCmd, nothing of our publisher.
build=$1
status=0
for program in g1_logger g1_diagnostics; do
  symbols=$(nm -C "$build/$program") || { echo "FAIL: cannot read $program"; exit 1; }
  if grep -E 'ChannelPublisher<|DataWriter<unitree_hg::msg::dds_::LowCmd_>|g1::CommandPublisher|g1::encode' <<<"$symbols"; then
    echo "FAIL: $program contains code that sends"
    status=1
  fi
done
# The same search must find something in the controller, otherwise it proves nothing.
symbols=$(nm -C "$build/g1_ctrl")
grep -qE 'g1::CommandPublisher' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
grep -qE 'DataWriter<unitree_hg::msg::dds_::LowCmd_>' <<<"$symbols" || { echo "FAIL: the search does not work"; status=1; }
[ $status = 0 ] && echo "test_no_sending_code: no sending code in the read-only programs"
exit $status
