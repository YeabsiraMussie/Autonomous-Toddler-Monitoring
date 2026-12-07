#!/usr/bin/env zsh
cd "${0:A:h:h}"
source scripts/session.zsh || exit 1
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
  IFS=, read -r name world moving visual start <<< "$spec"
  folder="$out/$name"
  mkdir "$folder" || exit 1
  print -r -- "$spec" > "$folder/plan.txt"
  if ! python3 scripts/check_ports.py > "$folder/preflight.txt" 2>&1; then
    echo "$name preflight-failed" | tee -a "$out/attempts.txt"
    continue
  fi
  hold=true
  opts=()
  [[ "$moving" == true ]] && { hold=false; opts+=(--moving); }
  [[ "$visual" == true ]] && opts+=(--visual)
  launch_args=()
  [[ -n "$start" ]] && launch_args+=("start:=${start//:/,}")
  setsid roslaunch toddler_sim following_reference.launch "world:=$world" "hold:=$hold" "rviz:=$visual" "${launch_args[@]}" > "$folder/launch.txt" 2>&1 &
  pid=$!
  timeout --kill-after=5 120 python3 scripts/following_trial.py "$folder" "$world" "${opts[@]}" > "$folder/client.txt" 2>&1
  rc=$?
  cleanup
  echo "$name $rc" | tee -a "$out/attempts.txt"
done
