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
  shift 4
  print -r -- "$name $mode $duration $world linear=${TODDLER_LINEAR_SPEED:-.04} angular=${TODDLER_ANGULAR_SPEED:-.18} ticks=${TODDLER_TARGET_GAIT_TICKS:-0} $*" >> "$output/planned.txt"
  if ! python3 scripts/check_ports.py > "$prefix.preflight.txt" 2>&1; then
    print -r -- "$name preflight" | tee -a "$output/attempts.txt"
    return 1
  fi
  roslaunch toddler_sim "$world.launch" "$@" > "$prefix.launch.txt" 2>&1 &
  launch_pid=$!
  local -a spawn
  spawn=(0 0)
  if [[ "$world" == realistic_playroom ]]; then
    spawn=(-0.15 -1)
  fi
  local -a capture_flags
  capture_flags=(--instrument)
  if [[ ${TODDLER_CAPTURE_SCANS:-false} == true ]]; then
    capture_flags+=(--scans)
  fi
  timeout 55 python3 scripts/qualify_motion.py "$mode" "$prefix" --duration "$duration" --target-gait-ticks "${TODDLER_TARGET_GAIT_TICKS:-0}" "$capture_flags[@]" --linear-speed "${TODDLER_LINEAR_SPEED:-.04}" --angular-speed "${TODDLER_ANGULAR_SPEED:-.18}" --spawn-xy "$spawn[@]" \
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
  envelope)
    shift
    typeset scenario name mode speed turn duration heading
    for scenario in "$@"; do
      IFS=, read -r name mode speed turn duration heading <<< "$scenario"
      TODDLER_LINEAR_SPEED=$speed TODDLER_ANGULAR_SPEED=$turn trial "$name" "$mode" "$duration" realistic_playroom         "spawn_yaw:=$heading" "stance_candidate:=${TODDLER_STANCE_CANDIDATE:-false}"         "contact_capture:=${TODDLER_CONTACT_CAPTURE:-false}"
    done
    ;;
  matrix)
    world=${2:-realistic_playroom}
    shift 2
    for index in "$@"; do
      heading=(0 0.5 -0.5 1.0 -1.0)
      duration=(0.7 1.1 1.4 1.65 2.0)
      for mode in ${=TODDLER_MATRIX_MODES:-forward backward lateral rotate combined}; do
        if [[ "$world" == realistic_playroom ]]; then
          trial "$mode-$index" "$mode" "$duration[$index]" "$world" "spawn_yaw:=$((1.57 + heading[index]))" "stance_candidate:=${TODDLER_STANCE_CANDIDATE:-false}" "gait_height_mm:=${TODDLER_GAIT_HEIGHT_MM:-40}"
        else
          trial "$mode-$index" "$mode" "$duration[$index]" "$world" "spawn_yaw:=$heading[$index]"
        fi
      done
    done
    ;;
  safety)
    for mode in forward disconnect stale_limits conflict estop pause clock_reset controller_fault; do
      trial "$mode-01" "$mode" 0.7 realistic_playroom "gait_height_mm:=${TODDLER_GAIT_HEIGHT_MM:-40}"
    done
    ;;
  smoke)
    trial forward-01 forward 0.7 baseline
    trial disconnect-01 disconnect 0.7 baseline
    trial estop-01 estop 0.7 baseline
    ;;
  trial)
    shift
    trial "$@"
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
