# Phase 4 mapping demonstration

Use the simulation VM in Zsh. These commands use the separate Phase 4
branch and local ROS/Gazebo ports. If preflight reports an active listener,
leave other sessions alone and use a free port pair in every terminal.

## Build the tools

The tested VM already has `map_server`. Gmapping was built from upstream
Melodic branches in a user-owned overlay. These setup commands need no
sudo and leave the installed ROS, Gazebo and Ubuntu versions intact.
Run the two clone commands only on the first setup.

```zsh
cd ~/jethexa_vm/src/toddler_sim
git checkout phase-4-slam
mkdir -p /tmp/jethexa-phase4-ros/src
git clone --branch melodic-devel https://github.com/ros-perception/openslam_gmapping.git /tmp/jethexa-phase4-ros/src/openslam_gmapping
git clone --branch melodic-devel https://github.com/ros-perception/slam_gmapping.git /tmp/jethexa-phase4-ros/src/slam_gmapping
git -C /tmp/jethexa-phase4-ros/src/openslam_gmapping checkout 5105476edb125bd3e05df3583b5817c486238dec
git -C /tmp/jethexa-phase4-ros/src/slam_gmapping checkout eec86068ceb92ebc433b435fe482db14c562f268
source /opt/ros/melodic/setup.zsh
cd /tmp/jethexa-phase4-ros
catkin build -j2 -p1
cd ~/jethexa_vm
catkin build toddler_sim --no-deps
```

The overlay lives in `/tmp` and may need rebuilding after a VM reboot.
If `rospack find map_server` fails, stop setup and consult the VM
administrator before installing any package system-wide.

## Show the simple room and live map

In terminal 1, launch Gazebo, Gmapping and RViz together.

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source scripts/session.zsh
source /tmp/jethexa-phase4-ros/devel/setup.zsh --extend
python3 scripts/check_ports.py && roslaunch toddler_sim mapping.launch world:=simple odometry:=raw gui:=true rviz:=true
```

RViz uses the `map` fixed frame. Pale cells are free, dark lines are
occupied, and the blue-gray area is unknown. Orange points are current
LiDAR returns. The robot model shows the pose supplied through the
Gmapping TF chain. The initial scan can reveal much of this small room
while the robot is standing.

In terminal 2, source the same ports. Inspect the motion status and
optionally check scan and map headers.

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source scripts/session.zsh
rostopic echo -n 1 /motion/status
rostopic echo -n 1 /scan/header
rostopic echo -n 1 /map/info
```

Wait for an idle phase, null source and clear latch. The monitor acquires
the manual lease, sends one bounded command, cancels and checks standing.
Run each movement separately and wait for its result before starting the
next.

```zsh
rosrun toddler_sim monitor_experiment.py forward --speed .02 --duration .79 --output ~/jethexa_experiments
```

After standing is confirmed, try a separate turn.

```zsh
rosrun toddler_sim monitor_experiment.py turn --speed .09 --duration .79 --output ~/jethexa_experiments
```

If a fault latches or the standing check fails, stop issuing motion
commands. Use the cancel or e-stop service as needed and follow the
[guarded recovery procedure](evidence/phase-3-envelope/RECOVERY.md).
A successful development pulse does not qualify the Phase 3 stop envelope.

For a realistic-room session, shut down the simple-room launch and repeat
terminal 1 with `world:=realistic`. Stay near the entrance start. The
mapping trial does not require doorway traversal. To compare alternate
odometry, use a fresh isolated launch and change only `odometry:=gyro` or
`odometry:=truth`. Ground-truth-assisted mode is a simulator diagnostic.

## Save, shut down and reopen

In terminal 2, while Gmapping is running and the robot is standing,
save the current map in a new directory.

```zsh
demo_map_dir=~/jethexa_maps/simple-$(date +%Y%m%d-%H%M%S)
mkdir -p "$demo_map_dir"
cd "$demo_map_dir"
rosrun map_server map_saver -f playroom
ls -l playroom.pgm playroom.yaml
rosservice call /motion/cancel
rostopic echo -n 1 /motion/status
```

After an idle standing confirmation with no source, press **Ctrl+C**
in terminal 1 and let roslaunch shut down. A latched unhealthy session
should be left disarmed and shut down without further motion attempts.
Keep the PGM and YAML together. Reopen the YAML and display the static
map in terminal 2 after the original launch exits.

```zsh
roslaunch toddler_sim map_review.launch map_file:="$demo_map_dir/playroom.yaml"
```

The saved-map viewer has no simulator, motion supervisor or localization
node. Press **Ctrl+C** to close the viewer.
