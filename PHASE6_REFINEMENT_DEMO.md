# Phase 6 refinement demonstration

Use Zsh on the simulation VM with the overlays built as in the
[Phase 6 setup](PHASE6_DEMO.md). The only moving model in this demo is the
isolated planar reference. Source both overlays for the project build.

```zsh
cd ~/jethexa_vm
source /opt/ros/melodic/setup.zsh
source /tmp/jethexa-phase5-ros/devel/setup.zsh --extend
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
catkin build toddler_sim --no-deps -j2 -p1 --no-status
```

Terminal 1 starts the reference on the isolated master.

```zsh
cd ~/jethexa_vm/src/toddler_sim
mkdir -p /tmp/phase6-refinement-demo/log
export ROS_HOME=/tmp/phase6-refinement-demo ROS_LOG_DIR=/tmp/phase6-refinement-demo/log
export TODDLER_SIM_ROS_PORT=15455 TODDLER_SIM_GAZEBO_PORT=15456
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source scripts/session.zsh
source /tmp/jethexa-phase6-ros/devel/setup.zsh --extend
python3 scripts/check_ports.py && roslaunch toddler_sim navigation_reference.launch world:=simple rviz:=true holonomic:=false
```

Terminal 2 inspects the guard and sends a short goal. The reference starts
near map `(-0.75, 0.30)`. In RViz, **2D Nav Goal** at approximately
`(-0.58, 0.30)` with +x heading is an equivalent input.

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15455 TODDLER_SIM_GAZEBO_PORT=15456
source scripts/session.zsh
rostopic info /phase6/diagnostic/cmd_vel
rostopic info /phase6/reference/validated_cmd_vel
rosparam get /move_base/DWAPlannerROS/vy_samples
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped "{header: {frame_id: map}, pose: {position: {x: -0.58, y: 0.30}, orientation: {w: 1.0}}}"
rostopic echo -n 2 /phase6/validation/status
```

Send an artificial camera inhibit while an active goal remains in progress,
then cancel and explicitly release the synthetic inhibit. All hazard inputs
in this procedure are synthetic.

```zsh
rostopic pub -1 /phase6/synthetic/hazard_inhibit std_msgs/Bool 'data: true'
rostopic echo -n 1 /phase6/validation/status
rostopic pub -1 /move_base/cancel actionlib_msgs/GoalID '{}'
rostopic pub -1 /phase6/synthetic/hazard_inhibit std_msgs/Bool 'data: false'
```

Press Ctrl+C in terminal 1. For automatic evidence collection on a free
master, use:

```zsh
cd ~/jethexa_vm/src/toddler_sim
mkdir -p /tmp/phase6-refinement-demo/log
export ROS_HOME=/tmp/phase6-refinement-demo ROS_LOG_DIR=/tmp/phase6-refinement-demo/log
export TODDLER_SIM_ROS_PORT=15455 TODDLER_SIM_GAZEBO_PORT=15456
scripts/refinement_suite.zsh /tmp/phase6-refinement-personal personal,simple,-0.80,0.37,0,false,false,true,false
ls /tmp/phase6-refinement-personal/personal
```

The standing Gazebo workflow remains in the [Phase 6 demo](PHASE6_DEMO.md).
Check `/motion/status` there for idle, null source and clear latch.
Its diagnostic output is separate from the gait.
