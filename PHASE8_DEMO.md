# Phase 8 personal demonstration

Use Zsh for each terminal in the Ubuntu VM. The reference demo uses the realistic playroom map and RViz with simulated target observations. The separate Gazebo launch keeps JetHexa stationary. The VM qualified WAV generation and playback timing, and its audio server exposed a null sink. Open the saved WAVs on a machine with working audio to hear them.

## Prepare and build

These commands use the existing Phase 5 and Phase 6 ROS overlays. They fetch offline engine files into `/tmp` without system installation. After setup the speech engines can run offline.

```zsh
cd ~/jethexa_vm/src/toddler_sim
git checkout phase-8-hri
scripts/setup_hri_audio.zsh /tmp/jethexa-phase8-audio
curl -fL --max-time 120 -o /tmp/phase8-vosk-model.zip https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip
python3 scripts/setup_hri_vosk.py --model-archive /tmp/phase8-vosk-model.zip

cd ~/jethexa_vm
source /opt/ros/melodic/setup.zsh
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
catkin build toddler_sim --no-deps -j2 -p1 --no-status
```

## Launch the RViz reference demo

Terminal 1.

```zsh
cd ~/jethexa_vm/src/toddler_sim
mkdir -p /tmp/phase8-demo/{log,out,inbox}
cp evidence/phase-8/synthetic-corpus/v0-00.wav /tmp/phase8-demo/inbox/hello.wav
export ROS_HOME=/tmp/phase8-demo ROS_LOG_DIR=/tmp/phase8-demo/log
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
source scripts/session.zsh
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
export PHASE8_AUDIO_PREFIX=/tmp/jethexa-phase8-audio/usr
export LD_LIBRARY_PATH="$PHASE8_AUDIO_PREFIX/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH):${LD_LIBRARY_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 scripts/check_ports.py && roslaunch toddler_sim hri_reference.launch world:=realistic rviz:=true output:=/tmp/phase8-demo/out audio_inbox:=/tmp/phase8-demo/inbox asr_backend:=vosk
```

Terminal 2. Wait for the nodes to appear, then publish a greeting. After playback has settled, submit the packaged synthetic Hello file.

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
source scripts/session.zsh
rosnode list
rostopic pub -1 /hri/monitoring toddler_sim/MonitoringEvent '{header: {stamp: now}, id: demo-greeting, event_type: greeting, severity: 1, confidence: 0.99, synthetic: true}'
sleep 3
rostopic pub -1 /hri/audio_file toddler_sim/SpeechFile '{header: {stamp: now}, id: demo-hello, filename: hello.wav, synthetic: true}'
```

Check `/hri/asr/status` for the recognizer result. A personal prerecorded WAV can be copied to the inbox and submitted with its filename, a fresh ID and `synthetic: false`. Use mono signed 16-bit PCM, 16 kHz, and 0.1–5 seconds. VM microphone input was unavailable. Use authorized recordings only.

Publish a visible synthetic target, then simulate loss and recovery. Leave several seconds between commands to watch RViz and the following state.

```zsh
rostopic pub -1 /phase7/synthetic/target_control std_msgs/String 'data: "{\"x\":1.23,\"y\":0.0,\"visible\":true}"'
sleep 5
rostopic pub -1 /phase7/synthetic/target_control std_msgs/String 'data: "{\"visible\":false}"'
sleep 3
rostopic pub -1 /phase7/synthetic/target_control std_msgs/String 'data: "{\"visible\":true}"'
```

Wait for playback to finish. Trigger a spoken rhyme followed by synthetic hazard inhibition. The safety path receives the existing hazard signal independently.

```zsh
rostopic pub -1 /hri/speech toddler_sim/RecognizedSpeech '{header: {stamp: now}, id: demo-rhyme, text: sing a song, confidence: 0.99, source: demo-fixture, synthetic: true}'
sleep 2
rostopic pub -1 /phase6/synthetic/hazard_inhibit std_msgs/Bool 'data: true'
sleep 4
rostopic pub -1 /phase6/synthetic/hazard_inhibit std_msgs/Bool 'data: false'
```

Send two fresh copies of a reported hazard with distinct IDs. The caregiver stream should retain both and identify the second audio suppression.

```zsh
python3 - <<'PY'
import time
import rospy
from toddler_sim.msg import MonitoringEvent
rospy.init_node('phase8_demo_cooldown', anonymous=True)
pub = rospy.Publisher('/hri/monitoring', MonitoringEvent, queue_size=2)
time.sleep(0.5)
for ident in ('demo-warning-first', 'demo-warning-refresh'):
    event = MonitoringEvent(id=ident, event_type='hazard', hazard_type='synthetic_fixture',
                            severity=3, confidence=0.99, synthetic=True)
    event.header.stamp = rospy.Time.now()
    pub.publish(event)
    time.sleep(0.15)
PY
tail -n 20 /tmp/phase8-demo/out/interactions.jsonl
ls -lh /tmp/phase8-demo/out/*.wav
rostopic echo -n 1 /phase7/status
```

For a continuous view run `rostopic echo /hri/caregiver` in a terminal configured as above. The reference demo contains no JetHexa gait process. Check `rosnode list` and the recorded [reference ROS graph](evidence/phase-8/integrated-vosk/ros-graph.json). Stop the launch with Ctrl+C in terminal 1.

## Optional stationary Gazebo and RViz

Start from the environment in terminal 1. Use different ports and a different output directory. The supervisor should show `idle` and `source: null` after startup. Leave navigation authorization disabled.

```zsh
export TODDLER_SIM_ROS_PORT=15455 TODDLER_SIM_GAZEBO_PORT=15456
source scripts/session.zsh
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
python3 scripts/check_ports.py && roslaunch toddler_sim hri_gazebo.launch world:=realistic gui:=true rviz:=true output:=/tmp/phase8-demo/gazebo audio_inbox:=/tmp/phase8-demo/inbox asr_backend:=vosk
```

In terminal 2, change the ports to the Gazebo pair and source `scripts/session.zsh` again. Run `rostopic echo -n 1 /motion/status` and re-run the greeting or audio-file commands with new IDs. This launch observes available HRI inputs while JetHexa stands. Use the reference launch to demonstrate target loss and following. Stop the Gazebo launch with Ctrl+C.

## Save an automated capture

With the demo launches closed, use a fresh directory.

```zsh
cd ~/jethexa_vm/src/toddler_sim
run_dir=$(mktemp -d /tmp/phase8-personal.XXXXXX)
scripts/hri_suite.zsh "$run_dir" personal,decision,false,vosk
python3 scripts/summarize_hri.py "$run_dir"
cat "$run_dir/attempts.txt"
ls "$run_dir/personal"
```
