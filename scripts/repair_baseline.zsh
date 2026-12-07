#!/usr/bin/env zsh
# A fresh loopback master for each simulation-only diagnostic attempt.
set -e
repo="${0:A:h:h}"
cd "$repo"
out=${1:?Evidence destination required}
shift
mkdir -p "$out"
out=${out:A}
: ${TODDLER_SIM_ROS_PORT:=15385} ${TODDLER_SIM_GAZEBO_PORT:=15386}
: ${PHASE3R_OVERLAY:="$repo/../phase-3r-ws/install"}
source "$PHASE3R_OVERLAY/setup.zsh"
source /usr/share/gazebo/setup.sh
setopt nounset
export TODDLER_SIM_ROS_PORT TODDLER_SIM_GAZEBO_PORT
export ROS_MASTER_URI="http://127.0.0.1:$TODDLER_SIM_ROS_PORT"
export GAZEBO_MASTER_URI="http://127.0.0.1:$TODDLER_SIM_GAZEBO_PORT"
export ROS_IP=127.0.0.1
export GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
unset ROS_HOSTNAME
pid=''
cleanup() {
  if [[ -n "$pid" ]]; then
    kill -INT "$pid" 2>/dev/null || true
    wait "$pid" || true
    pid=''
  fi
}
trap 'cleanup; exit 130' INT TERM
trap cleanup EXIT
for spec in "$@"; do
  IFS=, read -r name profile mode duration <<< "$spec"
  mkdir "$out/$name"
  folder="$out/$name"
  export ROS_HOME="$folder/ros"
  export ROS_LOG_DIR="$ROS_HOME/log"
  mkdir -p "$ROS_LOG_DIR"
  print -r -- "$spec" > "$folder/plan.txt"
  clear=false
  for retry in {1..8}; do
    if python3 scripts/check_ports.py >> "$folder/preflight.txt" 2>&1; then clear=true; break; fi
    sleep .5
  done
  if [[ "$clear" != true ]]; then
    print -r -- "$name preflight-failed" >> "$out/attempts.txt"
    continue
  fi
  launch=repair_flat.launch
  launch_options=("gui:=false")
  client=(scripts/repair_native_trial.py "$mode" "$folder/capture" --duration "$duration")
  case "$profile" in
    native) launch_options+=("legacy_gait:=true");;
    adapted) launch_options+=("legacy_gait:=true"); client+=(--adapted);;
    supervised) client=(scripts/qualify_motion.py "$mode" "$folder/capture" --duration "$duration" --instrument);;
    simple|realistic|guarded-restart)
      launch=playroom.launch
      spawn=(0 0)
      if [[ "$profile" != simple ]]; then
        launch=realistic_playroom.launch
        spawn=(-.15 -1)
        launch_options+=("contact_capture:=true")
      fi
      [[ "$profile" == guarded-restart ]] && launch_options+=("recovery_restart:=true")
      client=(scripts/qualify_motion.py "$mode" "$folder/capture" --duration "$duration" --instrument --spawn-xy "${spawn[@]}");;
    *) print -r -- "$name invalid-profile" >> "$out/attempts.txt"; continue;;
  esac
  timeout --kill-after=8 -s INT 115 roslaunch "$repo/launch/$launch" "${launch_options[@]}" > "$folder/launch.txt" 2>&1 &
  pid=$!
  rc=0
  timeout --kill-after=5 95 python3 "${client[@]}" > "$folder/client.txt" 2>&1 || rc=$?
  cleanup
  print -r -- "$name $rc" >> "$out/attempts.txt"
done
