#!/usr/bin/env zsh
# Run one GUI comparison case with the isolated installed project.
set -e -o pipefail
repo="${${(%):-%N}:A:h:h:h}"
workspace="${repo:h:h}"
model="$1"
out="$2"
shift 2
if [[ -e "$out" ]]; then
  print -u2 "Choose a new evaluation output directory."
  exit 2
fi
mkdir -p "$out"
out="${out:A}"
export ROS_HOME="$workspace/runtime/evaluation-ros"
source "$repo/scripts/animated_session.zsh"
ulimit -c 0
rosrun toddler_sim check_ports.py > "$out/ports.txt"
mode=visual
selected="$model"
if [[ "$model" == manual ]]; then
  mode=manual
  selected=animated
fi
roslaunch toddler_sim interactive_demo.launch mode:="$mode" toddler_model:="$selected" \
  gui:=true rviz:=false > "$out/launch.log" 2>&1 &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true; wait "$launch_pid" || true' EXIT
python3 "$repo/tools/phase9a3/record_demo.py" "$model" "$out" "$@" > "$out/probe.log" 2>&1
