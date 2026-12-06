#!/bin/bash
source /tmp/phase2r-c/env.bash
base=/tmp/phase2r-feedback
export ROS_MASTER_URI=http://127.0.0.1:17625 GAZEBO_MASTER_URI=http://127.0.0.1:17626
export ROS_HOME="$base/ros" ROS_LOG_DIR="$base/ros/log" PYTHONUNBUFFERED=1
exec >"$base/runs/clock-confirm.log" 2>&1
ss -ltn | grep -qE ':1762[56][[:space:]]' && exit 2
python3 "$base/clock_probe.py" >"$base/runs/clock-confirm.guest.jsonl" &
clock=$!
roslaunch "$base/realistic_playroom.launch" gui:=false rviz:=false spawn_x:=0 spawn_y:=0 spawn_yaw:=0 >"$base/runs/clock-confirm-supervisor.log" 2>&1 &
pid=$!
cleanup() {
  kill -INT "$pid" 2>/dev/null
  wait "$pid"
  echo "launch exit $?"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for i in {1..25}; do
  if grep -q 'PHASE2R_DIAG.*"kind": "settled"' "$base/runs/clock-confirm-supervisor.log"; then break; fi
  sleep 1
done
timeout 110 python3 "$base/external.py" >"$base/runs/clock-confirm.observer.jsonl" 2>&1 &
external=$!
timeout 110 python3 "$base/native.py" >"$base/runs/clock-confirm.native.jsonl" 2>&1 &
native=$!
wait "$external"
wait "$native"
wait "$clock"
