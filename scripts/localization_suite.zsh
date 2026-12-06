#!/usr/bin/env zsh
# Each named case gets a fresh local master, world, AMCL process and capture.
cd "${0:A:h:h}"
source scripts/session.zsh || exit 1
source "${TODDLER_AMCL_OVERLAY:-/tmp/jethexa-phase5-ros}/devel/setup.zsh" --extend || exit 1
set -u
output=${1:?Supply an evidence directory}
shift
mkdir -p "$output"
pid=''
cleanup() {
  if [[ -n "$pid" ]]; then
    kill -TERM "$pid" 2>/dev/null
    wait "$pid"
    pid=''
  fi
}
trap 'cleanup; exit 130' INT TERM
for spec in "$@"; do
  IFS=, read -r name world mode visual x y yaw dx dy da sx sy sa pulses global mask changed reseed <<< "$spec"
  folder="$output/$name"
  mkdir "$folder" || exit 1
  print -r -- "$spec" > "$folder/plan.txt"
  if ! python3 scripts/check_ports.py > "$folder/preflight.txt" 2>&1; then
    print -r -- "$name preflight failed" | tee -a "$output/attempts.txt"
    continue
  fi
  opts=()
  if [[ "$global" == true ]]; then
    opts+=(--global-localization)
  fi
  if [[ "$reseed" == true ]]; then
    opts+=(--reseed)
  fi
  setsid roslaunch toddler_sim localization.launch "world:=$world" "odometry:=$mode" "rviz:=$visual" "mask_half_angle_deg:=${mask:-0}" "changed_obstacles:=${changed:-false}" "spawn_x:=$x" "spawn_y:=$y" "spawn_yaw:=$yaw" > "$folder/launch.txt" 2>&1 &
  pid=$!
  timeout --kill-after=10 155 python3 scripts/localization_trial.py "$folder" --offset "$dx" "$dy" "$da" --sigma "$sx" "$sy" "$sa" --pulses "$pulses" "${opts[@]}" > "$folder/client.txt" 2>&1
  rc=$?
  if [[ "$visual" == true ]]; then
    window=$(xwininfo -root -tree | awk '/"localization.rviz.*RViz"/ && !found++ {print $1}')
    if [[ -n "$window" ]]; then
      import -window "$window" "$folder/live-rviz.png" 2> "$folder/screenshot.txt"
    fi
  fi
  cleanup
  print -r -- "$name $rc" | tee -a "$output/attempts.txt"
done
