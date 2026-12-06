#!/usr/bin/env zsh
# Use one fresh loopback master per case. Output is a new evidence directory.
cd "${0:A:h:h}"
source scripts/session.zsh || exit 1
source "${TODDLER_AMCL_OVERLAY:-/tmp/jethexa-phase5-ros}/devel/setup.zsh" --extend || exit 1
source "${TODDLER_NAV_OVERLAY:-/tmp/jethexa-phase6-ros}/devel/setup.zsh" --extend || exit 1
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
  IFS=, read -r name world holo visual obstacle mask scan crawl <<< "$spec"
  folder="$output/$name"
  mkdir "$folder" || exit 1
  print -r -- "$spec" > "$folder/plan.txt"
  if ! python3 scripts/check_ports.py > "$folder/preflight.txt" 2>&1; then
    print -r -- "$name preflight failed" | tee -a "$output/attempts.txt"
    continue
  fi
  opts=()
  if [[ "$obstacle" == virtual ]]; then
    launch=navigation_reference.launch
    opts+=(--virtual)
    extra=("crawl:=${crawl:-true}")
  else
    launch=navigation.launch
    extra=("crawl:=${crawl:-false}" "mask_half_angle_deg:=${mask:-0}" "scan_mode:=${scan:-live}")
    [[ "$obstacle" == true ]] && opts+=(--obstacles)
  fi
  setsid roslaunch toddler_sim "$launch" "world:=$world" "holonomic:=$holo" "rviz:=$visual" "${extra[@]}" > "$folder/launch.txt" 2>&1 &
  pid=$!
  timeout --kill-after=10 250 python3 scripts/navigation_trial.py "$folder" --world "$world" "${opts[@]}" > "$folder/client.txt" 2>&1
  rc=$?
  if [[ "$visual" == true ]]; then
    window=$(xwininfo -root -tree | awk '/"navigation(_reference)?.rviz.*RViz"/ && !found++ {print $1}')
    if [[ -n "$window" ]]; then
      import -window "$window" "$folder/live-rviz.png" 2> "$folder/screenshot.txt"
    fi
  fi
  cleanup
  print -r -- "$name $rc" | tee -a "$output/attempts.txt"
done
