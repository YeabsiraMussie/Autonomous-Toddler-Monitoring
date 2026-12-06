#!/bin/bash
source /tmp/phase2r-c/env.bash
base=/tmp/phase2r-feedback
export ROS_MASTER_URI=http://127.0.0.1:17625 GAZEBO_MASTER_URI=http://127.0.0.1:17626
export ROS_HOME="$base/ros" ROS_LOG_DIR="$base/ros/log" PYTHONUNBUFFERED=1
exec > "$base/runs/correlation.log" 2>&1
for ((i=0;i<60;i++)); do
  if ! systemctl --user is-active --quiet phase2r-feedback-diagnostics.service; then break; fi
  sleep 1
done
ss -ltn | grep -qE ':1762[56][[:space:]]' && exit 2
for cpu in $(python3 -c 'import os; print(*sorted(os.sched_getaffinity(0)))'); do
  python3 "$base/sentinel.py" "$cpu" 145 >"$base/runs/sentinel-$cpu.jsonl" 2>&1 &
done
roslaunch "$base/realistic_playroom.launch" gui:=true rviz:=true spawn_x:=0 spawn_y:=0 spawn_yaw:=0 >"$base/runs/realistic-correlation.log" 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null; wait "$pid"' EXIT
for i in {1..25}; do
  if grep -q 'PHASE2R_DIAG.*"kind": "settled"' "$base/runs/realistic-correlation.log"; then break; fi
  sleep 1
done
timeout 124 python3 "$base/external.py" >"$base/runs/realistic-correlation.observer.jsonl" 2>&1 &
external=$!
timeout 124 python3 "$base/native.py" >"$base/runs/realistic-correlation.native.jsonl" 2>&1 &
native=$!
wait "$external"
wait "$native"
