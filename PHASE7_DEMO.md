# Phase 7 personal demonstration

Use Zsh and the Phase 5 and 6 overlays from the [Phase 6 build guide](PHASE6_DEMO.md).
This demo moves the isolated reference on a saved playroom map and shows a
labelled synthetic proxy in RViz.

## Build

```zsh
cd ~/jethexa_vm/src/toddler_sim
git checkout phase-7-toddler-following
cd ~/jethexa_vm
source /opt/ros/melodic/setup.zsh
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
catkin build toddler_sim --no-deps -j2 -p1 --no-status
```

## Start a reference playroom

In terminal 1:

```zsh
cd ~/jethexa_vm/src/toddler_sim
mkdir -p /tmp/phase7-demo/log
export ROS_HOME=/tmp/phase7-demo ROS_LOG_DIR=/tmp/phase7-demo/log
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source scripts/session.zsh
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
python3 scripts/check_ports.py && roslaunch toddler_sim following_reference.launch world:=simple hold:=false rviz:=true
```

Use `hold:=true` for a stationary software check. The orange marker is
the target, with its uncertainty and exclusion overlays. Blue dots are
candidate observation poses and green marks the selected goal. The costmaps,
global route, reference pose and state text are in the same view.

In terminal 2:

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
source scripts/session.zsh
rostopic info /phase6/reference/validated_cmd_vel
rosmsg show toddler_sim/TargetObservation
rostopic pub -1 /phase7/synthetic/target_control std_msgs/String 'data: "{\"visible\":true,\"x\":0.25,\"y\":0.30}"'
rostopic echo -n 2 /phase7/status
rostopic pub -1 /phase7/synthetic/target_control std_msgs/String 'data: "{\"vx\":0.07}"'
rostopic pub -1 /phase7/synthetic/target_control std_msgs/String 'data: "{\"vx\":0.0}"'
rostopic echo -n 2 /phase7/status
```

For the realistic map, use `world:=realistic` and set the first target to
`x=1.0, y=0.0`. The `rostopic pub -1` calls stay connected for about
three seconds each, so the moving example shifts the target gradually by
about 0.21 m. Wait for a green goal and watch the reference reposition.

## Cancel, reacquire and inhibit

```zsh
rostopic pub -1 /phase7/synthetic/target_control std_msgs/String 'data: "{\"visible\":false}"'
rostopic echo -n 2 /phase7/status
rostopic pub -1 /phase7/synthetic/target_control std_msgs/String 'data: "{\"visible\":true}"'
rostopic pub -1 /phase6/synthetic/hazard_inhibit std_msgs/Bool 'data: true'
rostopic echo -n 2 /phase7/status
rostopic pub -1 /phase6/synthetic/hazard_inhibit std_msgs/Bool 'data: false'
rostopic echo -n 2 /phase7/status
```

A separate terminal on the reference master can watch cancellations with
`rostopic echo /move_base/cancel`. Releasing the fixture hazard starts a
fresh acquisition. To shut down, assert the synthetic hazard and press
Ctrl+C in terminal 1.

For the standing JetHexa view, use the original [Gazebo launch walkthrough](PHASE6_DEMO.md)
on a distinct port pair, such as 15455/15456, and inspect
`rostopic echo -n 1 /motion/status` for idle, null source and clear latch.
The Phase 7 reference graph contains no JetHexa controller. Keep the
terminal port settings aligned with the launch you want to inspect.

## Record experiments

Close the previous reference launch before collecting on the same ports.

```zsh
cd ~/jethexa_vm/src/toddler_sim
mkdir -p /tmp/phase7-demo/log
export ROS_HOME=/tmp/phase7-demo ROS_LOG_DIR=/tmp/phase7-demo/log
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
export DISPLAY=:0
scripts/following_suite.zsh /tmp/phase7-personal personal,simple,true,true
source scripts/session.zsh
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
OPENBLAS_NUM_THREADS=1 python3 scripts/summarize_following.py /tmp/phase7-personal
ls /tmp/phase7-personal/personal
```
