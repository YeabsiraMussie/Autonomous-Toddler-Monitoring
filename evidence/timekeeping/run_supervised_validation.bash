#!/bin/bash
# Invoked after the disarmed matrix. Uses a new overlay for the production supervisor.
set -o pipefail
base=${1:?Pass the absolute timekeeping run directory}
methods=$(cd -- "$(dirname -- "$0")" && pwd)
repo=$(cd -- "$methods/../.." && pwd)
vendor=$(cd -- "$repo/.." && pwd)/devel
mkdir -p "$base/movement"
exec > "$base/movement/sequence.log" 2>&1
python3 "$methods/summarize_stability.py" "$base/runs" "$base/stability.csv" || exit 2
echo "All five disarmed runs passed the gate at $(date -Is)"
mkdir -p "$base/ws/src"
[[ -e "$base/ws/src/toddler_sim" ]] || ln -s "$repo" "$base/ws/src/toddler_sim"
(
    cd "$base/ws" &&
    catkin config --extend "$vendor" --install &&
    catkin build toddler_sim --no-deps --no-status
) >"$base/movement/catkin.log" 2>&1 || exit 3
source "$base/ws/install/setup.bash"
source /usr/share/gazebo/setup.sh
export TODDLER_SIM_ROS_PORT=17825 TODDLER_SIM_GAZEBO_PORT=17826
export ROS_MASTER_URI=http://127.0.0.1:17825 GAZEBO_MASTER_URI=http://127.0.0.1:17826
export ROS_IP=127.0.0.1 GAZEBO_IP=127.0.0.1
export ROS_HOME="$base/motion-ros" ROS_LOG_DIR="$base/motion-ros/log"
export GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
export PYTHONUNBUFFERED=1
unset ROS_HOSTNAME
server=
cleanup() {
    if [[ -n "$server" ]]; then
        timeout 5 rosnode kill /jethexa/controller_spawner >/dev/null 2>&1
        kill -INT "$server" 2>/dev/null
        wait "$server"
        echo "launch shutdown status $?"
        server=
    fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
launch() {
    local dir="$base/movement/$1"
    shift
    mkdir "$dir" || exit 3
    python3 "$repo/scripts/check_ports.py" >"$dir/preflight.log" 2>&1 || exit 3
    roslaunch toddler_sim realistic_playroom.launch spawn_x:=0 spawn_y:=0 spawn_yaw:=0 "$@" >"$dir/launch.log" 2>&1 &
    server=$!
    echo "begin ${dir##*/} $(date -Is)"
}
launch diagnostics
# Wait for the motion service to appear so rospy chooses simulation time.
for ((i=0;i<25;i++)); do
    if timeout 2 rosparam get /use_sim_time 2>/dev/null | grep -qi true; then break; fi
    sleep 1
done
timeout 40 python3 "$methods/probe_live_diagnostics.py" >"$base/movement/diagnostics/result.json" 2>"$base/movement/diagnostics/client.log"
echo "live diagnostic check exit $?"
cleanup
for mode in forward backward lateral rotate estop disconnect gui-forward; do
    if [[ "$mode" == gui-forward ]]; then
        launch "$mode" gui:=true rviz:=true
        trial=forward
    else
        launch "$mode"
        trial="$mode"
    fi
    prefix="$base/movement/$mode/trial"
    timeout 65 python3 "$repo/scripts/qualify_motion.py" "$trial" "$prefix" --duration 1.4 >"$prefix.client.log" 2>&1
    echo "$mode trial exit $?"
    cleanup
done
echo "supervised validation complete"
