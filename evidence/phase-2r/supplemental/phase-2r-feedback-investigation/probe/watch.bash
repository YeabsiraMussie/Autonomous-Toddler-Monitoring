#!/bin/bash
source /tmp/phase2r-c/env.bash
export ROS_MASTER_URI=http://127.0.0.1:17625 ROS_HOME=/tmp/phase2r-feedback/ros ROS_LOG_DIR=/tmp/phase2r-feedback/ros/log
base=/tmp/phase2r-feedback
for name in realistic-both basic-both realistic-headless basic-headless realistic-gazebo basic-gazebo; do
  while ! grep -q "^begin $name " "$base/runs/suite.log"; do sleep 1; done
  if grep -q "^end $name " "$base/runs/suite.log"; then continue; fi
  python3 "$base/external.py" > "$base/runs/$name.observer.jsonl" 2>&1 &
  watcher=$!
  while ! grep -q "^end $name " "$base/runs/suite.log"; do
    if ! systemctl --user is-active --quiet phase2r-feedback-diagnostics.service; then break; fi
    sleep 1
  done
  kill -TERM "$watcher" 2>/dev/null
  wait "$watcher" 2>/dev/null
done
