#!/usr/bin/env zsh
# Dedicated master for the reference workload.
set -e
repo="${0:A:h:h}"
cd "$repo"
source "${PHASE9A_OVERLAY:-$repo/../../install}/setup.zsh"
out=${1:?Supply an unused output directory}
seconds=${2:-1800}
mkdir "$out"
out=${out:A}
mkdir -p "$out"/{inbox,ros/log}
cp evidence/phase-8/synthetic-corpus/v0-00.wav "$out/inbox/demo-hello.wav"
export ROS_HOME="$out/ros" ROS_LOG_DIR="$out/ros/log"
export TODDLER_SIM_ROS_PORT=22225 TODDLER_SIM_GAZEBO_PORT=22226
export ROS_MASTER_URI=http://127.0.0.1:22225 GAZEBO_MASTER_URI=http://127.0.0.1:22226 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export PHASE8_AUDIO_PREFIX=/tmp/jethexa-phase8-audio/usr
export LD_LIBRARY_PATH="$PHASE8_AUDIO_PREFIX/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH):${LD_LIBRARY_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 scripts/check_ports.py > "$out/preflight.txt"
print -r -- "virtual $seconds 22225 22226 18222" > "$out/plan.txt"
roslaunch "$repo/launch/phase9a.launch" mode:=virtual dashboard_port:=18222 "output:=$out" "audio_inbox:=$out/inbox" > "$out/launch.txt" 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
trap 'exit 130' INT TERM
for i in {1..40}; do
 if timeout 1 rosparam get /phase9a/mode >/dev/null 2>&1; then break; fi
 sleep .5
done
rc=0
timeout --kill-after=5 $((seconds+80)) python3 scripts/phase9a1_soak.py "$out" --seconds "$seconds" > "$out/client.txt" 2>&1 || rc=$?
print -r -- "$rc" > "$out/exit.txt"
exit "$rc"
