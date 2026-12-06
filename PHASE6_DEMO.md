# Phase 6 planning demonstration

Use Zsh on the simulation VM. The stationary launch holds JetHexa disarmed. The planner publishes only to `/phase6/diagnostic/cmd_vel`. This demonstration uses the simple room's known-space start at Gazebo `(-0.75, 0.30)` and ROS/Gazebo port pair 15465/15466.

## 1. Build the overlays and workspace

Use the Phase 5 AMCL overlay. If it needs rebuilding, follow the [Phase 5 build instructions](PHASE5_DEMO.md). Phase 6 builds upstream Navigation 1.16.7 against the installed Melodic costmap and message dependencies. The example uses the same pinned Navigation checkout as Phase 5. Run its clone command only if `/tmp/p5-navigation` is absent.

```zsh
git clone --branch melodic-devel https://github.com/ros-planning/navigation.git /tmp/p5-navigation
git -C /tmp/p5-navigation checkout c81a8b1da643a58fe31957b6da2aa02f1ddc3fc7
mkdir -p /tmp/jethexa-phase6-ros/src
for pkg in nav_core base_local_planner clear_costmap_recovery rotate_recovery navfn dwa_local_planner move_base; do
  [[ -e "/tmp/jethexa-phase6-ros/src/$pkg" ]] || ln -s "/tmp/p5-navigation/$pkg" "/tmp/jethexa-phase6-ros/src/$pkg"
done
source /opt/ros/melodic/setup.zsh
cd /tmp/jethexa-phase6-ros
PYTHONUNBUFFERED=1 catkin build -j3 -p2 --no-status
cd ~/jethexa_vm
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
catkin build toddler_sim --no-deps -j2 -p1 --no-status
```

## 2. Open the stationary simulation and RViz

In terminal 1:

```zsh
cd ~/jethexa_vm/src/toddler_sim
git checkout phase-6-navigation
mkdir -p /tmp/phase6-demo/log
export ROS_HOME=/tmp/phase6-demo ROS_LOG_DIR=/tmp/phase6-demo/log
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source scripts/session.zsh
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
python3 scripts/check_ports.py && roslaunch toddler_sim navigation.launch world:=simple gui:=true rviz:=true crawl:=true
```

In terminal 2:

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
source scripts/session.zsh
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
rostopic echo -n 1 /motion/status
rostopic info /phase6/diagnostic/cmd_vel
rosnode info /move_base
```

Wait for idle with a null source and clear latch. The diagnostic topic publisher should be `/move_base`. The motion supervisor and controllers should be absent from its subscriber list. In RViz enable **Global costmap**, **Local costmap**, **NavFn path**, **DWA selected trajectory** and **DWA sampled trajectories**. Toggle the costmaps individually to see the different windows.

Use **2D Pose Estimate** near the known simple-room pose `(-0.75, 0.30)`, pointing in the +x direction. The following equivalent seed and stationary scan requests avoid placing the initial pose by eye:

```zsh
rostopic pub -1 /initialpose geometry_msgs/PoseWithCovarianceStamped "{header: {frame_id: map}, pose: {pose: {position: {x: -0.75, y: 0.30}, orientation: {w: 1.0}}, covariance: [0.0625,0,0,0,0,0, 0,0.0625,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.1225]}}"
for i in {1..12}; do rosservice call /request_nomotion_update; sleep 0.4; done
rostopic echo -n 1 /amcl_pose
```

Use **2D Nav Goal** roughly 0.7 m to the right of the robot, within free space. Alternatively publish the same goal directly:

```zsh
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped "{header: {frame_id: map}, pose: {position: {x: -0.05, y: 0.30}, orientation: {w: 1.0}}}"
timeout 5 rostopic echo /phase6/diagnostic/cmd_vel
```

The global path and local samples should update while JetHexa stays in its standing hold. To use the realistic room, restart terminal 1 with `world:=realistic`, seed near map `(0, 0)) pointing along +x, and select a goal roughly at `(0.7, 0)`. Add `holonomic:=true` at launch to compare lateral velocity candidates.

## 3. Add and remove an obstacle

In the default simple-room session above, put a tall box ahead of the standing robot while the goal is active.

```zsh
cat > /tmp/phase6-demo-box.sdf <<'SDF'
<sdf version="1.6"><model name="phase6_demo_box"><static>true</static><link name="body">
  <collision name="box"><geometry><box><size>0.24 0.24 0.42</size></box></geometry></collision>
  <visual name="box"><geometry><box><size>0.24 0.24 0.42</size></box></geometry></visual>
</link></model></sdf>
SDF
rosrun gazebo_ros spawn_model -sdf -file /tmp/phase6-demo-box.sdf -model phase6_demo_box -x -0.20 -y 0.30 -z 0.21
rostopic echo -n 1 /move_base/global_costmap/costmap/info
rosservice call /gazebo/delete_model "model_name: 'phase6_demo_box'"
rostopic pub -1 /move_base/cancel actionlib_msgs/GoalID '{}'
rostopic echo -n 1 /motion/status
```

Watch the changed obstacle cells and the route. Visibility matters for clearing. Parts of a prior mark may persist until new rays cross them. With a goal active, disable the planning scan, wait a second, and restore it:

```zsh
rosservice call /phase6/enable_scan 'data: false'
sleep 2
rosservice call /phase6/enable_scan 'data: true'
```

## 4. Demonstrate idealized reference navigation

Stop the stationary launch with Ctrl+C. Start the separate reference launch on the alternate master in terminal 1. Its own planar state supplies TF and odometry on that master.

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15455 TODDLER_SIM_GAZEBO_PORT=15456
source scripts/session.zsh
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
python3 scripts/check_ports.py && roslaunch toddler_sim navigation_reference.launch world:=simple rviz:=true crawl:=true
```

Use **2D Nav Goal** near map `(-0.49, 0.30)` facing +x. Watch the idealized pose arrow move. This launch contains the map, planners and kinematic fixture. The stationary launch contains Gazebo and JetHexa.

## 5. Capture data and shut down

After closing the visual launches, start the automated suite on a free loopback port pair:

```zsh
cd ~/jethexa_vm/src/toddler_sim
mkdir -p /tmp/phase6-demo/log
export ROS_HOME=/tmp/phase6-demo ROS_LOG_DIR=/tmp/phase6-demo/log
export TODDLER_SIM_ROS_PORT=15465 TODDLER_SIM_GAZEBO_PORT=15466
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
scripts/navigation_suite.zsh /tmp/phase6-personal personal,simple,false,false,true,0,live,true
OPENBLAS_NUM_THREADS=1 python3 scripts/evaluate_navigation.py /tmp/phase6-personal
ls /tmp/phase6-personal/personal
```

For a live session, cancel with `rostopic pub -1 /move_base/cancel actionlib_msgs/GoalID '{}'` in a terminal sourced to that session's port. With JetHexa loaded, check idle standing with `rostopic echo -n 1 /motion/status`. Press **Ctrl+C** in the launch terminal.
