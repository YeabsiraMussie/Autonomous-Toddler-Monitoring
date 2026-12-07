#!/usr/bin/env zsh
# Run one synthetic-only interface or fault contract in a fresh ROS graph.
set -e
repo="${0:A:h:h}"
cd "$repo"
source "${PHASE9A_OVERLAY:-$repo/../../install}/setup.zsh"
out=${1:?Unused output directory}
scenario=${2:?Contract or fault scenario}
rp=${3:?Dedicated ROS port}
gp=$((rp+1))
http=$((rp-4200))
mkdir "$out"
out=${out:A}
mkdir -p "$out"/{inbox,ros/log}
export ROS_HOME="$out/ros" ROS_LOG_DIR="$out/ros/log"
export TODDLER_SIM_ROS_PORT="$rp" TODDLER_SIM_GAZEBO_PORT="$gp"
export ROS_MASTER_URI="http://127.0.0.1:$rp" GAZEBO_MASTER_URI="http://127.0.0.1:$gp" ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export PHASE8_AUDIO_PREFIX=/tmp/jethexa-phase8-audio/usr
export LD_LIBRARY_PATH="$PHASE8_AUDIO_PREFIX/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH):${LD_LIBRARY_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 scripts/check_ports.py > "$out/preflight.txt"
print -r -- "$scenario $rp $gp $http" > "$out/plan.txt"
mode=virtual
if [[ "$scenario" == contract ]]; then mode=cv; fi
launch_file="$repo/launch/phase9a.launch"
if [[ "$scenario" == delayed_start ]]; then
  python3 - "$launch_file" "$out/delayed.launch" <<'PYTHON'
import sys, xml.etree.ElementTree as ET
tree = ET.parse(sys.argv[1])
root = tree.getroot()
hri = [node for node in root.findall('include') if node.get('file','').endswith('/hri.launch')]
assert len(hri)==1
root.remove(hri[0])
tree.write(sys.argv[2], encoding='unicode')
PYTHON
  launch_file="$out/delayed.launch"
fi
timeout --kill-after=5 -s INT 95 roslaunch "$launch_file" "mode:=$mode" "dashboard_port:=$http"   "output:=$out" "audio_inbox:=$out/inbox" > "$out/launch.txt" 2>&1 &
pid=$!
mock=''
cleanup() {
  if [[ -n "$mock" ]]; then kill -INT "$mock" 2>/dev/null || true; wait "$mock" || true; fi
  kill -INT "$pid" 2>/dev/null || true
  wait "$pid" || true
}
trap cleanup EXIT
for i in {1..36}; do
  if timeout 1 rosparam get /phase9a/mode >/dev/null 2>&1; then break; fi
  sleep .4
done
rc=0
if [[ "$scenario" == contract ]]; then
  python3 scripts/phase9a1_caregiver_mock.py "$out/mock-receipts.jsonl" > "$out/mock.txt" 2>&1 &
  mock=$!
  timeout --kill-after=3 65 python3 scripts/phase9a1_contract.py "$out" > "$out/client.txt" 2>&1 || rc=$?
else
  timeout --kill-after=3 65 python3 scripts/phase9a1_fault.py "$out" "$scenario" > "$out/client.txt" 2>&1 || rc=$?
fi
print -r -- "$rc" > "$out/exit.txt"
exit "$rc"
