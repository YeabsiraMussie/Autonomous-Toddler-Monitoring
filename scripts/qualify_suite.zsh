#!/usr/bin/env zsh
# One isolated launch per attempt. Keep failed attempts and launch output.
cd "${0:A:h:h}"
source scripts/session.zsh || exit 1
set -u
output=${1:?Supply a new evidence directory}
output=${output:A}
mkdir "$output" || exit 1
launch_pid=''
cleanup() {
  if [[ -n "$launch_pid" ]]; then
    kill -INT "$launch_pid" 2>/dev/null
    wait "$launch_pid"
    launch_pid=''
  fi
}
trap 'cleanup; exit 130' INT TERM
trial() {
  local name=$1 mode=$2 duration=$3 world=$4
  local prefix="$output/$name"
  if ! python3 scripts/check_ports.py > "$prefix.preflight.txt" 2>&1; then
    print -r -- "$name preflight" | tee -a "$output/attempts.txt"
    return 1
  fi
  roslaunch toddler_sim "$world.launch" > "$prefix.launch.txt" 2>&1 &
  launch_pid=$!
  timeout 40 python3 scripts/qualify_motion.py "$mode" "$prefix" --duration "$duration" \
    > "$prefix.client.txt" 2>&1
  local rc=$?
  cleanup
  print -r -- "$name $rc" | tee -a "$output/attempts.txt"
}
shift
if (( $# == 0 )); then
  set -- {01..05} probes
fi
case $1 in
  smoke)
    trial forward-01 forward 0.7 baseline
    trial disconnect-01 disconnect 0.7 baseline
    trial estop-01 estop 0.7 baseline
    ;;
  trial)
    shift
    trial "$1" "$2" "${3:-0.7}" "${4:-baseline}"
    ;;
  recovery)
    for index in 01 03 05; do
      trial "forward-$index" forward 0.7 baseline
      trial "backward-$index" backward 0.7 baseline
    done
    trial stale_limits-01 stale_limits 0.7 baseline
    ;;
  probes)
    trial playroom-forward forward 0.7 playroom
    for mode in pause clock_reset controller_fault stale_limits; do
      trial "$mode-01" "$mode" 0.7 baseline
    done
    ;;
  *)
    for index in "$@"; do
      if [[ "$index" == probes ]]; then
        trial playroom-forward forward 0.7 playroom
        for mode in pause clock_reset controller_fault stale_limits; do
          trial "$mode-01" "$mode" 0.7 baseline
        done
        continue
      fi
      for mode in forward backward lateral rotate disconnect conflict estop combined; do
        trial "$mode-$index" "$mode" 0.7 baseline
      done
      for mode in forward backward lateral rotate combined; do
        trial "validation-$mode-$index" "$mode" 1.4 baseline
      done
    done
    ;;
esac
