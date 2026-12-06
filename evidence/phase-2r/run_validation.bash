#!/usr/bin/env bash
# Source the isolated overlay and ROS/Gazebo environment before using this runner.
set -u
methods=$(cd -- "$(dirname -- "$0")" && pwd)
repo=$(cd -- "$methods/../.." && pwd)
mode=${1:?Pass benchmark or validate}
base=${2:?Pass a new absolute output directory}
mkdir "$base" || exit 1
export GAZEBO_MODEL_PATH="$(rospack find toddler_sim)/models:${GAZEBO_MODEL_PATH:-}"
if [[ "$mode" == benchmark || "$mode" == validate ]]; then
    g++ -shared -fPIC "$methods/gui_probe.cc" -o "$base/gui_probe.so" \
        $(pkg-config --cflags --libs gazebo OGRE OGRE-Paging OGRE-Terrain) || exit 1
fi
python3 "$repo/scripts/check_ports.py" || exit 1
exec > "$base/suite-$mode.log" 2>&1
export PYTHONUNBUFFERED=1
server=
client=
cleanup() {
    if [[ -n "$client" ]]; then
        kill -TERM "$client" 2>/dev/null
        wait "$client"
        printf 'client shutdown exit %s\n' "$?"
    fi
    if [[ -n "$server" ]]; then
        kill -INT "$server" 2>/dev/null
        wait "$server"
        printf 'roslaunch shutdown exit %s\n' "$?"
    fi
    client= server=
}
trap 'cleanup' EXIT
trap 'exit 130' INT TERM
launch() {
    local name=$1 kind=$2 mode=$3
    shift 3
    dir="$base/$name"
    mkdir -p "$dir"
    printf 'Starting %s at %s\n' "$name" "$(date -Is)"
    start=$(python3 -c 'import time; print(time.monotonic())')
    roslaunch toddler_sim "$kind.launch" gui:=false "$@" > "$dir/launch.log" 2>&1 &
    server=$!
    if [[ "$mode" == gui ]]; then
        for ((i=0;i<60;i++)); do
            if (echo >/dev/tcp/127.0.0.1/${TODDLER_SIM_GAZEBO_PORT:?}) 2>/dev/null; then break; fi
            sleep .15
        done
        PHASE2R_GUI_PROBE="$dir" gzclient -g "$base/gui_probe.so" > "$dir/gui.log" 2>&1 &
        client=$!
        printf 'benchmark_camera -1.42 -1.92 1.60 0 0.34 1.01\n' > "$dir/view.txt"
    fi
}
measure() {
    local duration=$1
    local args=()
    if [[ -n "$client" ]]; then args+=(--gui-pid "$client"); fi
    timeout "$((duration+120))" python3 "$methods/probe_runtime.py" "$dir/runtime" "$start" "$server" \
        --duration "$duration" "${args[@]}"
}
view() {
    printf '%s\n' "$*" > "$dir/view.tmp"
    mv "$dir/view.tmp" "$dir/view.txt"
    local i
    for ((i=0;i<40;i++)); do
        if [[ -s "$dir/$1.png" ]]; then return; fi
        sleep .25
    done
}
case "$mode" in
  benchmark)
    for run in simple-1 realistic-1 realistic-2 simple-2; do
        case "$run" in
          simple*) launch "$run" playroom gui ;;
          realistic*) launch "$run" realistic_playroom gui spawn_x:=0 spawn_y:=0 spawn_yaw:=0 ;;
        esac
        measure 22
        echo "$run measurement exit $?"
        if [[ "$run" == realistic-1 ]]; then
            view gazebo-entrance -1.46 -1.91 1.52 0 .29 1.09
            view gazebo-storage 1.85 -1.8 1.58 0 .30 2.38
            view gazebo-table -2.02 -1.18 1.49 0 .25 .48
        fi
        cleanup
        sleep 2
    done
    ;;
  validate)
    launch standard realistic_playroom headless rviz:=true spawn_x:=0 spawn_y:=0 spawn_yaw:=0
    measure 10
    echo "standard measurement exit $?"
    timeout 60 python3 "$repo/scripts/qualify_motion.py" forward "$dir/forward" --duration 1.4 > "$dir/forward.log" 2>&1
    echo "standard movement exit $?"
    timeout 65 python3 "$methods/probe_geometry.py" "$dir/combined.json" > "$dir/geometry.log" 2>&1
    echo "standard geometry exit $?"
    timeout 65 python3 "$methods/probe_contacts.py" "$dir/contacts.json" > "$dir/contacts.log" 2>&1
    echo "standard contact probes exit $?"
    for window in $(xprop -root _NET_CLIENT_LIST | sed 's/.*# //;s/,//g'); do
        if xprop -id "$window" WM_CLASS 2>/dev/null | grep -qi 'rviz'; then
            import -window "$window" "$dir/rviz-scan.png"
            break
        fi
    done
    cleanup
    launch hazard-all realistic_playroom headless variant:=hazard_test
    measure 10
    echo "hazard-all measurement exit $?"
    timeout 50 python3 "$methods/probe_geometry.py" "$dir/scan-fit.json" --scan-only > "$dir/geometry.log" 2>&1
    echo "hazard-all scan fit exit $?"
    cleanup
    launch hazard-selective realistic_playroom headless variant:=standard fallen_chair:=true
    measure 8
    echo "hazard-selective measurement exit $?"
    cleanup
    launch simple-regression playroom headless
    measure 8
    echo "simple measurement exit $?"
    timeout 60 python3 "$repo/scripts/qualify_motion.py" forward "$dir/forward" --duration 1.4 > "$dir/forward.log" 2>&1
    echo "simple movement exit $?"
    cleanup
    launch doorway realistic_playroom headless spawn_x:=-1.5 spawn_y:=-1.96 spawn_yaw:=-1.5707963
    measure 5
    timeout 110 python3 "$methods/probe_geometry.py" "$dir/doorway.json" --doorway > "$dir/geometry.log" 2>&1
    echo "doorway geometry exit $?"
    cleanup
    launch final-visual realistic_playroom gui
    measure 15
    view gazebo-entrance -1.46 -1.91 1.52 0 .22 1.09
    view gazebo-storage 1.80 -1.78 1.56 0 .22 2.36
    view gazebo-table -2.02 -1.18 1.49 0 .22 .48
    view gazebo-doorway -0.64 -.45 1.40 0 .30 -2.06
    cleanup
    launch stability realistic_playroom headless
    measure 300
    echo "stability measurement exit $?"
    cleanup
    ;;
  *) exit 2 ;;
esac
