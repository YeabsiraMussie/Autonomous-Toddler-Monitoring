#!/usr/bin/env zsh
# Stationary mapping and localization on independent loopback masters.
set -e
repo="${0:A:h:h}"
cd "$repo"
: ${PHASE3R_OVERLAY:="$repo/../phase-3r-ws/install"}
source "$PHASE3R_OVERLAY/setup.zsh"
source /usr/share/gazebo/setup.sh
out=${1:?Evidence destination required}
shift
mkdir -p "$out"
out=${out:A}
export ROS_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
unset ROS_HOSTNAME
for spec in "$@"; do
  IFS=, read -r fixture rp gp <<< "$spec"
  [[ "$fixture" == mapping || "$fixture" == localization ]] || exit 1
  folder="$out/$fixture"
  mkdir -p "$folder/ros/log"
  export ROS_HOME="$folder/ros" ROS_LOG_DIR="$folder/ros/log"
  export TODDLER_SIM_ROS_PORT="$rp" TODDLER_SIM_GAZEBO_PORT="$gp"
  export ROS_MASTER_URI="http://127.0.0.1:$rp" GAZEBO_MASTER_URI="http://127.0.0.1:$gp"
  if ! python3 scripts/check_ports.py > "$folder/preflight.txt" 2>&1; then
    print -r -- "$fixture preflight-failed" >> "$out/attempts.txt"
    continue
  fi
  timeout --kill-after=6 -s INT 105 roslaunch "$repo/launch/$fixture.launch" "world:=simple" > "$folder/launch.txt" 2>&1 &
  launch_pid=$!
  trap 'kill -INT "$launch_pid" 2>/dev/null || true; wait "$launch_pid" || true' EXIT
  rc=0
  timeout --kill-after=5 75 python3 "scripts/${fixture}_trial.py" "$folder/data" --pulses 0 > "$folder/client.txt" 2>&1 || rc=$?
  print -r -- "$fixture $rc" >> "$out/attempts.txt"
  kill -INT "$launch_pid" 2>/dev/null || true
  wait "$launch_pid" || true
  trap - EXIT
done
