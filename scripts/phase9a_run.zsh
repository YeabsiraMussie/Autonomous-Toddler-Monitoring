#!/usr/bin/env zsh
# A disposable master and run directory for each development or held-out trial.
set -e
repo="${0:A:h:h}"
cd "$repo"
source "${PHASE9A_OVERLAY:-$repo/../../install}/setup.zsh"
source /usr/share/gazebo/setup.sh
out=${1:?Supply an unused output directory}
case_name=${2:?Supply a scenario}
rp=${3:?Supply a dedicated ROS port}
gp=${4:?Supply a dedicated Gazebo port}
http_port=${5:-18090}
mkdir "$out"
out=${out:A}
mkdir -p "$out/inbox" "$out/ros/log"
cp evidence/phase-8/synthetic-corpus/v0-00.wav "$out/inbox/demo-hello.wav"
export TODDLER_SIM_ROS_PORT="$rp" TODDLER_SIM_GAZEBO_PORT="$gp"
export ROS_MASTER_URI="http://127.0.0.1:$rp" GAZEBO_MASTER_URI="http://127.0.0.1:$gp" ROS_IP=127.0.0.1
export ROS_HOME="$out/ros" ROS_LOG_DIR="$out/ros/log"
export GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
export PHASE8_AUDIO_PREFIX=${PHASE8_AUDIO_PREFIX:-/tmp/jethexa-phase8-audio/usr}
export LD_LIBRARY_PATH="$PHASE8_AUDIO_PREFIX/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH):${LD_LIBRARY_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset ROS_HOSTNAME
print -r -- "$case_name $rp $gp $http_port" > "$out/plan.txt"
if ! python3 scripts/check_ports.py > "$out/preflight.txt" 2>&1; then
  print preflight-failed > "$out/exit.txt"
  exit 1
fi
mode=virtual
flags=()
client=(scripts/phase9a_trial.py "$out" "$case_name")
case "$case_name" in
  integrated) client=(scripts/hri_trial.py "$out" integrated);;
  decision) mode=hri; client=(scripts/hri_trial.py "$out" decision);;
  cv) mode=cv;;
  sustained) mode=stationary; client+=(--seconds "${PHASE9A_SUSTAIN_S:-60}");;
  asr) flags+=("vosk_root:=/tmp/phase9a-intentional-missing-vosk");;
  engine_failed) export PHASE8_AUDIO_PREFIX=/tmp/phase9a-intentional-missing-tts;;
  playback_failed) flags+=("playback_mode:=alsa" "alsa_device:=hw:99,0");;
  consumer|navigation|goal) ;;
  visualization) mode=visualization; client=(scripts/phase9a_visualization.py "$out");;
  *) print unknown-case > "$out/exit.txt"; exit 2;;
esac
if [[ ${PHASE9A_RVIZ:-false} == true ]]; then
  flags+=("rviz:=true")
  [[ "$case_name" != integrated ]] || client+=(--visual)
fi
timeout --kill-after=6 -s INT 127 roslaunch "$repo/launch/phase9a.launch"   "mode:=$mode" "dashboard_port:=$http_port" "output:=$out" "audio_inbox:=$out/inbox" "${flags[@]}"   > "$out/launch.txt" 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
for i in {1..35}; do
  if timeout 1 rosnode list >/dev/null 2>&1; then break; fi
  sleep .2
done
if [[ "$case_name" == integrated ]]; then
  # The file fixture must not race the ASR playback gate at launch.
  sleep 3
fi
rc=0
timeout --kill-after=4 108 python3 "${client[@]}" > "$out/client.txt" 2>&1 || rc=$?
print -r -- "$rc" > "$out/exit.txt"
exit "$rc"
