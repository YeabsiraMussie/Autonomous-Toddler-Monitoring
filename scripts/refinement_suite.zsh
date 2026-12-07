#!/usr/bin/env zsh
cd "${0:A:h:h}"
source scripts/session.zsh || exit 1
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend || exit 1
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend || exit 1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=${1:?Provide an evidence directory}
shift
mkdir -p "$out"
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
  IFS=, read -r name room x y yaw holo cone full visual <<< "$spec"
  folder="$out/$name"
  mkdir "$folder" || exit 1
  print -r -- "$spec" > "$folder/plan.txt"
  if ! python3 scripts/check_ports.py > "$folder/preflight.txt" 2>&1; then
    echo "$name preflight-failed" | tee -a "$out/attempts.txt"
    continue
  fi
  hold=true
  samples=1
  opts=()
  [[ "$holo" == true ]] && samples=5
  if [[ "$full" == true ]]; then
    opts=(--full)
    hold=false
  fi
  if [[ "$full" == replay ]]; then
    opts=(--replay)
  fi
  setsid roslaunch toddler_sim navigation_reference.launch "world:=$room" "start:=[$x,$y,$yaw]" \
    "holonomic:=$holo" "forward_cone:=$cone" "hold:=$hold" "rviz:=$visual" > "$folder/launch.txt" 2>&1 &
  pid=$!
  timeout --kill-after=5 140 python3 scripts/refinement_trial.py "$folder" "$room" "$yaw" --vy-samples "$samples" "${opts[@]}" > "$folder/client.txt" 2>&1
  rc=$?
  cleanup
  echo "$name $rc" | tee -a "$out/attempts.txt"
done
