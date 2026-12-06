#!/usr/bin/env zsh
# Each named case gets a fresh local master, world, SLAM process and capture.
cd "${0:A:h:h}"
source scripts/session.zsh || exit 1
source "${TODDLER_GMAPPING_OVERLAY:-/tmp/jethexa-phase4-ros}/devel/setup.zsh" --extend || exit 1
set -u
output=${1:?Supply an evidence directory}
shift
mkdir -p "$output"
pid=''
cleanup() {
  if [[ -n "$pid" ]]; then
    kill -INT "$pid" 2>/dev/null
    wait "$pid"
    pid=''
  fi
}
trap 'cleanup; exit 130' INT TERM
for spec in "$@"; do
  IFS=, read -r name world mode visual <<< "$spec"
  folder="$output/$name"
  mkdir "$folder" || exit 1
  print -r -- "$spec" > "$folder/plan.txt"
  if ! python3 scripts/check_ports.py > "$folder/preflight.txt" 2>&1; then
    print -r -- "$name preflight failed" | tee -a "$output/attempts.txt"
    continue
  fi
  roslaunch toddler_sim mapping.launch "world:=$world" "odometry:=$mode" "rviz:=$visual" > "$folder/launch.txt" 2>&1 &
  pid=$!
  timeout 120 python3 scripts/mapping_trial.py "$folder" > "$folder/client.txt" 2>&1
  rc=$?
  if [[ "$visual" == true ]]; then
    window=$(xwininfo -root -tree | awk '/"mapping.rviz.*RViz"/ && !found++ {print $1}')
    if [[ -n "$window" ]]; then
      import -window "$window" "$folder/live-rviz.png" 2> "$folder/screenshot.txt"
    fi
  fi
  cleanup
  print -r -- "$name $rc" | tee -a "$output/attempts.txt"
done
