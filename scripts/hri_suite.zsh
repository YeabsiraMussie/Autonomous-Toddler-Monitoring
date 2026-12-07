#!/usr/bin/env zsh
# Each case owns a new isolated ROS master.
cd "${0:A:h:h}"
source scripts/session.zsh || exit 1
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend || exit 1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PHASE8_AUDIO_PREFIX=${PHASE8_AUDIO_PREFIX:-/tmp/jethexa-phase8-audio/usr}
multiarch=$(dpkg-architecture -qDEB_HOST_MULTIARCH)
export LD_LIBRARY_PATH="$PHASE8_AUDIO_PREFIX/lib/$multiarch:${LD_LIBRARY_PATH:-}"
out=${1:?Provide a fresh evidence directory}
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
  IFS=, read -r name mode visual backend <<< "$spec"
  folder="$out/$name"
  mkdir "$folder" || exit 1
  print -r -- "$spec" > "$folder/plan.txt"
  mkdir "$folder/inbox"
  cp evidence/phase-8/synthetic-corpus/v0-00.wav "$folder/inbox/demo-hello.wav"
  if ! python3 scripts/check_ports.py > "$folder/preflight.txt" 2>&1; then
    echo "$name preflight-failed" | tee -a "$out/attempts.txt"
    continue
  fi
  launch=hri.launch
  opts=()
  extra=()
  prefix="$PHASE8_AUDIO_PREFIX"
  if [[ "$mode" == integrated || "$mode" == baseline ]]; then
    launch=hri_reference.launch
    enabled=true
    [[ "$mode" == baseline ]] && enabled=false
    extra=("world:=realistic" "hri:=$enabled" "rviz:=${visual:-false}")
  fi
  if [[ "$mode" == gazebo-on || "$mode" == gazebo-off ]]; then
    launch=hri_gazebo.launch
    enabled=false
    [[ "$mode" == gazebo-on ]] && enabled=true
    extra=("hri:=$enabled")
  fi
  extra+=("asr_backend:=${backend:-pocketsphinx}")
  [[ "$visual" == true ]] && opts+=(--visual)
  [[ "$mode" == engine_failed ]] && prefix=/tmp/phase8-forced-missing-engine
  [[ "$mode" == playback_failed ]] && extra+=("playback_mode:=alsa" "alsa_device:=hw:99,0")
  PHASE8_AUDIO_PREFIX="$prefix" setsid roslaunch toddler_sim "$launch" \
    "output:=${folder:A}" "audio_inbox:=${folder:A}/inbox" "${extra[@]}" > "$folder/launch.txt" 2>&1 &
  pid=$!
  ready=false
  for i in {1..45}; do
    if timeout 2 rosnode list >/dev/null 2>&1; then ready=true; break; fi
    kill -0 "$pid" 2>/dev/null || break
    sleep .3
  done
  if [[ "$ready" != true ]]; then
    cleanup
    echo "$name launch-failed" | tee -a "$out/attempts.txt"
    continue
  fi
  if [[ "$mode" == gazebo-on || "$mode" == gazebo-off ]]; then
    timeout --kill-after=5 70 python3 scripts/hri_standing_probe.py "$folder" "$enabled" > "$folder/client.txt" 2>&1
  else
    timeout --kill-after=5 130 python3 scripts/hri_trial.py "$folder" "$mode" "${opts[@]}" > "$folder/client.txt" 2>&1
  fi
  rc=$?
  cleanup
  echo "$name $rc" | tee -a "$out/attempts.txt"
done
