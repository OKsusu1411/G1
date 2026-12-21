#!/usr/bin/env bash
# Read-only look at the G1 onboard computer before anything is installed there (DEP-010). Run by the researcher.
# From the workstation, nothing is copied to or written on the robot:
#   ssh <user>@<jetson> 'bash -s' < tools/deploy/check_onboard_env.sh | tee jetson_env.txt
# No sudo, no installation, no file written, no DDS, no packet sent to the robot network, no process touched.
# Output contains: versions, interface names and addresses, names of running programs, DDS/ROS lines of ~/.bashrc.
LC_ALL=C; export LC_ALL
h() { printf '\n== %s\n' "$1"; }
have() { command -v "$1" >/dev/null 2>&1; }
first() { if have "$1"; then "$@" 2>&1 | head -1; else echo "$1: not found"; fi; }

h system
uname -srm
sed -n 's/^PRETTY_NAME=//p' /etc/os-release
cat /etc/nv_tegra_release 2>/dev/null | head -1
[ -r /proc/device-tree/model ] && { tr -d '\0' < /proc/device-tree/model; echo; }
have dpkg-query && dpkg-query -W -f='${Package} ${Version}\n' nvidia-jetpack nvidia-l4t-core 2>/dev/null
date

h toolchain
getconf GNU_LIBC_VERSION
for t in g++ cmake make git curl python3 tmux; do case $t in tmux) first tmux -V ;; *) first "$t" --version ;; esac; done
ls /usr/bin/g++-* 2>/dev/null
cxx=$(ldconfig -p 2>/dev/null || /sbin/ldconfig -p); lib=$(echo "$cxx" | awk '/libstdc\+\+\.so\.6 /{print $NF; exit}')
echo "libstdc++ $lib: newest $(grep -aoE 'GLIBCXX_3\.4\.[0-9]+' "$lib" 2>/dev/null | sort -Vu | tail -1)"
if have g++; then
  printf '#include <optional>\n#include <string_view>\n#include <atomic>\nstatic_assert(std::atomic<bool>::is_always_lock_free);static_assert(sizeof(void*)==8);int main(){}\n' |
    g++ -std=c++17 -fsyntax-only -x c++ - && echo "C++17 syntax check: ok"
fi

h resources
echo "CPUs online $(cat /sys/devices/system/cpu/online) of $(nproc --all); governor $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null); clock now/max $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq 2>/dev/null)/$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq 2>/dev/null) kHz"
echo "power mode file: $(cat /var/lib/nvpmodel/status 2>/dev/null || echo unreadable)"
cat /proc/loadavg
free -m | sed -n 1,2p
df -h "$HOME" | tail -1
echo "real-time priority limit $(ulimit -r), locked memory $(ulimit -l)"; uname -v

h network
if have ip; then ip -br -4 addr; ip -4 route; ip link show lo | head -1; else cat /proc/net/dev; fi

h "environment that can change the DDS library or its settings"
env | grep -E '^(LD_LIBRARY_PATH|LD_PRELOAD|CYCLONEDDS_URI|RMW_IMPLEMENTATION|ROS_[A-Z_]+)=' || echo "this shell: none set"
grep -nE 'ros|cyclone|CYCLONEDDS|LD_LIBRARY_PATH|unitree' "$HOME/.bashrc" "$HOME/.profile" "$HOME/.bash_profile" 2>/dev/null
echo "$cxx" | grep -E 'libddsc|libddscxx|libonnxruntime|yaml-cpp' || echo "no DDS, ONNX Runtime or yaml-cpp in the system library cache"
ls -d /opt/ros/* "$HOME"/unitree* "$HOME"/cyclonedds* /opt/unitree* /unitree* 2>/dev/null

h "running programs (names only)"
ps -eo user:12,pcpu,comm --sort=-pcpu | head -16
ps -eo comm | sort -u | grep -iE 'unitree|ros|dds|g1|sport|motion|lowlevel|ai_|master|python' || echo "no obvious robot program"

h "session"
echo "shell $SHELL, user groups: $(id -nG)"
echo "KillUserProcesses: $(grep -hE '^ *KillUserProcesses' /etc/systemd/logind.conf 2>/dev/null || echo default)"
grep -hE '^ *(ClientAliveInterval|ClientAliveCountMax|TCPKeepAlive)' /etc/ssh/sshd_config 2>/dev/null || echo "sshd keep-alive: defaults"
echo; echo "end of check"
