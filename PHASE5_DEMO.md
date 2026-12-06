# Phase 5 AMCL demonstration

Use Zsh on the simulation VM. This session uses ROS on loopback port 15465 and Gazebo on port 15466. Close any prior simulation you started on those ports. Preflight can detect other users of the ports.

## 1. Build the workspace

The VM has ROS Melodic `map_server` 1.16.7. Phase 5 built AMCL 1.16.7 from the upstream Melodic source. The overlay is in `/tmp` and may need rebuilding after reboot. Run the clone and symlink commands on first setup.

```zsh
cd ~/jethexa_vm/src/toddler_sim
git checkout phase-5-localization
mkdir -p /tmp/jethexa-phase5-ros/src
git clone --branch melodic-devel https://github.com/ros-planning/navigation.git /tmp/p5-navigation
git -C /tmp/p5-navigation checkout c81a8b1da643a58fe31957b6da2aa02f1ddc3fc7
ln -s /tmp/p5-navigation/amcl /tmp/jethexa-phase5-ros/src/amcl
source /opt/ros/melodic/setup.zsh
cd /tmp/jethexa-phase5-ros
catkin build amcl -j2 -p1
cd ~/jethexa_vm
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
catkin build toddler_sim --no-deps -j2 -p1
```

## 2. Launch Gazebo, load the map and open RViz

In terminal 1, run:

```zsh
cd ~/jethexa_vm/src/toddler_sim
mkdir -p /tmp/jethexa-phase5-demo/log
export ROS_HOME=/tmp/jethexa-phase5-demo ROS_LOG_DIR=/tmp/jethexa-phase5-demo/log
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source scripts/session.zsh
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
python3 scripts/check_ports.py && roslaunch toddler_sim localization.launch world:=simple odometry:=raw gui:=true rviz:=true
```

For the realistic room, replace `world:=simple` with `world:=realistic`. The launcher chooses its saved Phase 4 map. To specify it directly, add `map_file:="$PWD/evidence/phase-4/simple-raw-2/final.yaml"`. Use `realistic-raw-1` for the realistic room.

In terminal 2, connect to the same master and check the data:

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
source scripts/session.zsh
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
rostopic echo -n 1 /map/info
rostopic echo -n 1 /scan/header
rostopic echo -n 1 /motion/status
```

RViz shows the saved map, orange scan points, green particles, the red AMCL estimate and the robot model in `map`. In the default spawn of either room, the nominal starting map pose is near `(0, 0)` and points to the right in the top-down view. Click **2D Pose Estimate**, click near the spawn, and drag an arrow in the heading direction. The tool publishes `/initialpose`. To obtain scan updates while standing:

```zsh
for i in {1..12}; do
  rosservice call /request_nomotion_update
  sleep 0.5
done
rostopic echo -n 1 /amcl_pose
rostopic echo -n 1 /particlecloud/header
```

## 3. Move, record and try relocalization

Check motion status for `phase: idle`, a null source and a clear latch before each command. Use the existing monitor for a separate forward pulse. Wait for its standing confirmation before continuing.

```zsh
rostopic echo -n 1 /motion/status
rosrun toddler_sim monitor_experiment.py forward --speed .02 --duration .79 --output ~/jethexa_experiments
```

While disarmed, use **2D Pose Estimate** to choose a point away from the robot or an incorrect heading. Request stationary updates again. Compare the red estimate with the visibly known start, since a small cloud may indicate a wrong hypothesis. For manual recovery, reapply a correct approximate pose. To try global initialization separately, call `rosservice call /global_localization` and repeat the no-motion update loop. Keep motion disarmed throughout that experiment.

For a fresh quantitative run, stop the demo first. This command starts a fresh isolated simulation, initializes AMCL near the nominal spawn, streams the existing bounded four-pulse profile and records timestamps, truth and stationarity. Change the case name or use a new evidence directory for each run.

```zsh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_HOME=/tmp/jethexa-phase5-demo ROS_LOG_DIR=/tmp/jethexa-phase5-demo/log
scripts/localization_suite.zsh /tmp/phase5-personal personal,simple,raw,false,0,0,0,.05,-.05,.10,.25,.25,.35,4,false
python3 scripts/evaluate_localization.py /tmp/phase5-personal
ls /tmp/phase5-personal/personal
```

To record in a running session after an RViz seed, keep the robot standing
and use a fresh output directory:

```zsh
python3 scripts/localization_trial.py /tmp/phase5-personal/rviz-seed --observe
python3 scripts/evaluate_localization.py /tmp/phase5-personal
```

Numerical errors use the registered Phase 4 maps. The suite creates a
fresh simulation per case.

## 4. Shut down

Cancel the lease in terminal 2 and check for idle standing. If the supervisor reports a fault or standing cannot be confirmed, end the experiment and retain the monitor output. In terminal 1, press **Ctrl+C** to close the launch and its simulator processes.

```zsh
rosservice call /motion/cancel
rostopic echo -n 1 /motion/status
```
