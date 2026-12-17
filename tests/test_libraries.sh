#!/bin/bash
# With ROS 2 in the environment, LD_LIBRARY_PATH leads to another CycloneDDS. Our programs must still load the one of
# the SDK. The test puts an empty library with the same name there and looks at what the loader really takes.
build=$1 sdk=$2
foreign=$(mktemp -d)
trap 'rm -r "$foreign"' EXIT
for name in libddsc.so.0 libddscxx.so.0 libonnxruntime.so.1; do
  echo 'int foreign_library;' | cc -shared -fPIC -x c - -o "$foreign/$name" -Wl,-soname,$name || exit 1
done
status=0
for program in g1_ctrl g1_logger g1_diagnostics; do
  loaded=$(LD_LIBRARY_PATH=$foreign ldd "$build/$program")
  echo "$program:"; grep -E 'libdds|libonnx' <<<"$loaded"
  grep -q "$foreign" <<<"$loaded" && { echo "FAIL: $program loads a foreign library"; status=1; }
  for name in libddsc libddscxx; do
    path=$(awk -v n="$name.so.0" '$1 == n {print $3}' <<<"$loaded")
    [ "$(dirname "$(realpath "$path")")" = "$(realpath "$sdk")" ] || { echo "FAIL: $name from $path"; status=1; }
  done
done
# The trap must be a real one: a program without our RPATH falls into it.
echo 'int main(){return 0;}' | cc -x c - -x none -Wl,--no-as-needed "$sdk/libddsc.so" -o "$foreign/plain" 2>/dev/null
LD_LIBRARY_PATH=$foreign ldd "$foreign/plain" | grep -q "$foreign/libddsc" || { echo "FAIL: the test proves nothing"; status=1; }
[ $status = 0 ] && echo "test_libraries: all programs use the libraries they were built with"
exit $status
