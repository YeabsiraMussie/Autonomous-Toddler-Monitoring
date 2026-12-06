#!/bin/bash
source /tmp/phase2r-c/env.bash
base=/tmp/phase2r-feedback
export ROS_MASTER_URI=http://127.0.0.1:17625 GAZEBO_MASTER_URI=http://127.0.0.1:17626
export ROS_HOME="$base/ros" ROS_LOG_DIR="$base/ros/log" PYTHONUNBUFFERED=1
mkdir -p "$base/runs"
exec >"$base/runs/suite.log" 2>&1
pid=
cleanup() {
  if [[ -n "$pid" ]]; then
    kill -INT "$pid" 2>/dev/null
    wait "$pid"
    echo "launch exit $?"
    pid=
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for name in realistic-both basic-both realistic-headless basic-headless realistic-gazebo basic-gazebo; do
  case "$name" in realistic*) kind=realistic_playroom; spawn=(spawn_x:=0 spawn_y:=0 spawn_yaw:=0);; *) kind=playroom; spawn=();; esac
  gui=false; rviz=false
  [[ "$name" == *-gazebo || "$name" == *-both ]] && gui=true
  [[ "$name" == *-both ]] && rviz=true
  for i in {1..30}; do
    if ! ss -ltn | grep -qE ':1762[56][[:space:]]'; then break; fi
    sleep 1
  done
  if ss -ltn | grep -qE ':1762[56][[:space:]]'; then echo 'test ports still in use'; exit 2; fi
  echo "begin $name $(date -Is)"
  roslaunch "$base/$kind.launch" gui:=$gui rviz:=$rviz "${spawn[@]}" >"$base/runs/$name.log" 2>&1 &
  pid=$!
  for i in {1..25}; do
    if grep -q 'PHASE2R_DIAG.*"kind": "settled"' "$base/runs/$name.log"; then break; fi
    if ! kill -0 "$pid" 2>/dev/null; then break; fi
    sleep 1
  done
  if grep -q 'PHASE2R_DIAG.*"kind": "settled"' "$base/runs/$name.log"; then
    for i in {1..18}; do
      cat /proc/stat | head -1 >>"$base/runs/$name.cpu"
      cat /proc/loadavg >>"$base/runs/$name.cpu"
      ps -eo comm,pcpu,rss | grep -E '^(gzserver|gzclient|rviz)[[:space:]]' >>"$base/runs/$name.cpu"
      sleep 5
    done
  else
    echo "no settled event $name"
  fi
  cleanup
  echo "end $name $(date -Is)"
done
