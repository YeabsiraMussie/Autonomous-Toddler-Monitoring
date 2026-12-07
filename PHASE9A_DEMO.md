# Phase 9A demonstration

Use Zsh. The virtual demo uses the saved realistic playroom map and RViz. Gazebo visualization is a separate launch and has no authorized movement source. Use a fresh directory for each run. The VM audio server exposes a null sink, so the default player uses WAV duration to exercise queue timing. Transfer the generated WAVs to a machine with working audio to listen.

## Build and prepare audio

```zsh
cd ~/jethexa_vm/phase-9a-ws
source /opt/ros/melodic/setup.zsh
source ~/jethexa_vm/devel/setup.zsh --extend
source /tmp/jethexa-phase4-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
catkin build -w ~/jethexa_vm/phase-9a-ws toddler_sim --no-deps -j2 -p1 --no-status
cd ~/jethexa_vm/phase-9a-ws/src/toddler_sim
test -r /tmp/jethexa-phase8-vosk/libvosk.so || python3 scripts/setup_hri_vosk.py
test -x /tmp/jethexa-phase8-audio/usr/bin/espeak-ng || scripts/setup_hri_audio.zsh /tmp/jethexa-phase8-audio
```

The existing ROS and manufacturer underlays are external dependencies. The two audio commands reuse the Phase 8 pinned model and non-system package extraction. No cloud speech service is used at runtime.

## Realistic playroom reference

In terminal 1.

```zsh
cd ~/jethexa_vm/phase-9a-ws/src/toddler_sim
source ~/jethexa_vm/phase-9a-ws/install/setup.zsh
export TODDLER_SIM_ROS_PORT=19325 TODDLER_SIM_GAZEBO_PORT=19326
export ROS_MASTER_URI=http://127.0.0.1:19325 GAZEBO_MASTER_URI=http://127.0.0.1:19326 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export PHASE8_AUDIO_PREFIX=/tmp/jethexa-phase8-audio/usr
export LD_LIBRARY_PATH="$PHASE8_AUDIO_PREFIX/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH):${LD_LIBRARY_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
phase9a_demo=$(mktemp -d /tmp/phase9a-demo.XXXXXX)
mkdir -p "$phase9a_demo"/{inbox,out,ros/log}
cp evidence/phase-8/synthetic-corpus/v0-00.wav "$phase9a_demo/inbox/demo-hello.wav"
export ROS_HOME="$phase9a_demo/ros" ROS_LOG_DIR="$phase9a_demo/ros/log"
print -r -- "$phase9a_demo" > /tmp/phase9a-personal-path.txt
python3 scripts/check_ports.py && roslaunch "$PWD/launch/phase9a.launch" mode:=virtual world:=realistic rviz:=true dashboard_port:=18193 "output:=$phase9a_demo/out" "audio_inbox:=$phase9a_demo/inbox"
```

Open [the local monitor](http://127.0.0.1:18193/) in Firefox. Wait for **Ready**. Select **Show target**, then **Move target**. Watch the target and search geometry in RViz. To stop moving the proxy while keeping it visible, run the following from terminal 2. When the reference is following, issue **Recreational speech** followed by **Hazard on**. Inspect the guard, audio interruption and caregiver event. Use **Hazard off**, **Lose target**, and **Show target** to exercise cancellation and reacquisition. The **Synthetic Hello WAV** button uses the decoder. Wait for playback and the gate tail to clear first.

```zsh
cd ~/jethexa_vm/phase-9a-ws/src/toddler_sim
source ~/jethexa_vm/phase-9a-ws/install/setup.zsh
export ROS_MASTER_URI=http://127.0.0.1:19325 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
rostopic pub -1 /phase7/synthetic/target_control std_msgs/String 'data: "{\"vx\":0.0,\"vy\":0.0}"'
rostopic info /phase6/reference/validated_cmd_vel
rosnode list
rostopic echo /phase9a/caregiver
```

The validated command subscriber is the reference model in the demo. There is no `/jethexa_controller` in this launch.

In a separate terminal with the same ROS environment, try sensor loss while following and inspect the guard. Stopping the mock recorder leaves direct caregiver publication and console receipt available. Restart the master for a clean repeat.

```zsh
rosservice call /phase6/enable_scan false
sleep 2
rosservice call /phase6/enable_scan true
rosnode kill /hri_recorder
phase9a_demo=$(cat /tmp/phase9a-personal-path.txt)
ls -lh "$phase9a_demo/out"/*.wav
tail -n 15 "$phase9a_demo/out/caregiver-phase9a.jsonl"
tail -n 12 "$phase9a_demo/out/system-resources.csv"
```

The run files already record the evidence. Stop terminal 1 with Ctrl+C before reusing the ports. To preserve the demo output, copy the directory printed below to your evidence storage.

```zsh
cat /tmp/phase9a-personal-path.txt
```

## Disarmed Gazebo and RViz

Run this in a fresh terminal configured as in terminal 1. It uses a separate master, including a separate TF tree. It does not launch the reference model. The documented Gazebo port has an existing console-log directory in this VM.

```zsh
cd ~/jethexa_vm/phase-9a-ws/src/toddler_sim
source ~/jethexa_vm/phase-9a-ws/install/setup.zsh
source /usr/share/gazebo/setup.sh
export TODDLER_SIM_ROS_PORT=19465 TODDLER_SIM_GAZEBO_PORT=15466
export ROS_MASTER_URI=http://127.0.0.1:19465 GAZEBO_MASTER_URI=http://127.0.0.1:15466 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export PHASE8_AUDIO_PREFIX=/tmp/jethexa-phase8-audio/usr
export LD_LIBRARY_PATH="$PHASE8_AUDIO_PREFIX/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH):${LD_LIBRARY_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
phase9a_viz=$(mktemp -d /tmp/phase9a-gazebo.XXXXXX)
mkdir -p "$phase9a_viz"/{inbox,out,ros/log}
cp evidence/phase-8/synthetic-corpus/v0-00.wav "$phase9a_viz/inbox/demo-hello.wav"
export ROS_HOME="$phase9a_viz/ros" ROS_LOG_DIR="$phase9a_viz/ros/log"
python3 scripts/check_ports.py && roslaunch "$PWD/launch/phase9a.launch" mode:=visualization world:=realistic gui:=true rviz:=true dashboard_port:=18194 "output:=$phase9a_viz/out" "audio_inbox:=$phase9a_viz/inbox"
```

From a second terminal sourced against the same overlay and using `ROS_MASTER_URI=http://127.0.0.1:19465`, inspect the idle state and the denied authorization. The visualization dashboard is at [port 18194](http://127.0.0.1:18194/). Visualization readiness also awaits AMCL pose initialization. An RViz 2D Pose Estimate can seed localization without arming motion.

```zsh
source ~/jethexa_vm/phase-9a-ws/install/setup.zsh
export ROS_MASTER_URI=http://127.0.0.1:19465 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
rostopic echo -n 1 /motion/status
rosservice call /motion/authorize_manual
```

The response should have `success: false` with `source_disabled`. Shut down with Ctrl+C in the launch terminal.

## Repeatable captures

With the demo closed, run a fresh capture. Each requires a distinct port pair and output directory.

```zsh
cd ~/jethexa_vm/phase-9a-ws/src/toddler_sim
phase9a_capture=$(mktemp -d /tmp/phase9a-capture.XXXXXX)
scripts/phase9a_run.zsh "$phase9a_capture/virtual" integrated 19325 19326 18193
scripts/phase9a_run.zsh "$phase9a_capture/interface" cv 20025 20026 18200
scripts/phase9a_run.zsh "$phase9a_capture/alsa-fault" playback_failed 19725 19726 18197
python3 scripts/phase9a_evaluate.py "$phase9a_capture"
```
