#!/usr/bin/env zsh
# One independently spawned, supervised simulation on a reserved port pair.
set -e
repo="${0:A:h:h}"
cd "$repo"
out=${1:?Supply a new trial directory}
candidate=${2:?Specify true or false for the inertia candidate}
world=${3:?Specify simple or realistic}
mode=${4:-forward}
duration=${5:-.7}
blend=${6:-false}
overlay=${FIDELITY_OVERLAY:-"$repo/../../install"}
source "$overlay/setup.zsh"
source /usr/share/gazebo/setup.sh
mkdir "$out"
out=${out:A}
export ROS_HOME="$out/ros" ROS_LOG_DIR="$out/ros/log"
mkdir -p "$ROS_LOG_DIR"
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export ROS_MASTER_URI="http://127.0.0.1:${TODDLER_SIM_ROS_PORT:?}"
export GAZEBO_MASTER_URI="http://127.0.0.1:${TODDLER_SIM_GAZEBO_PORT:?}"
export GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
printf '%s,%s,%s,%s,%s\n' "$candidate" "$world" "$mode" "$duration" "$blend" > "$out/plan.csv"
if ! python3 scripts/check_ports.py > "$out/preflight.txt" 2>&1; then
  print preflight-failed > "$out/exit.txt"
  exit 1
fi
timeout --kill-after=5 -s INT 78 roslaunch "$repo/launch/fidelity_trial.launch"   "candidate:=$candidate" "world:=$world" "blend:=$blend" > "$out/launch.txt" 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
spawn=(0 0)
[[ "$world" != realistic ]] || spawn=(-0.15 -1)
rc=0
timeout --kill-after=5 58 python3 scripts/qualify_motion.py "$mode" "$out/capture"   --duration "$duration" --instrument --scans --spawn-xy "${spawn[@]}" > "$out/client.txt" 2>&1 || rc=$?
print -r -- "$rc" > "$out/exit.txt"
exit "$rc"
