# JetHexa toddler simulation

This ROS Melodic package adds a Gazebo 9 playroom, configurable planar LiDAR,
RViz display, reference odometry and bounded gait diagnostics. The manufacturer
packages remain in the existing workspace. See [test results](TEST_RESULTS.md)
for the current verification status and [technical report](TECHNICAL_REPORT.md)
for the controller and TF details.

## Build and start

Run these commands in two Zsh terminals inside the JetHexa Ubuntu VM. Leave
only one simulation launch running at a time.

In terminal 1:

```zsh
cd ~/jethexa_vm
source /opt/ros/melodic/setup.zsh
catkin build toddler_sim --no-deps
source src/toddler_sim/scripts/session.zsh
python3 src/toddler_sim/scripts/check_ports.py && roslaunch toddler_sim baseline.launch
```

The preflight checks the default local ROS port and the two project ports.
The launch starts its own ROS master at 127.0.0.1:11425 and Gazebo at
127.0.0.1:11426. If preflight fails because a process owns a port, identify it
before launching. If those listeners belong to another session, leave them
alone and choose a free pair. Export the same overrides in both terminals
before sourcing the session script. For example:

```zsh
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source src/toddler_sim/scripts/session.zsh
```

Keep the VM disconnected from any physical robot ROS network.

For the playroom after shutting down the baseline, run in terminal 1:

```zsh
python3 src/toddler_sim/scripts/check_ports.py && roslaunch toddler_sim playroom.launch gui:=true rviz:=true
```

Gazebo should show JetHexa at the centre of the furnished room, with a doorway
in the south wall. RViz should show the robot and orange scan points in
`odom`. Look for wall segments and a nearer return from the foam block on the
positive X side. For headless use, omit the two GUI arguments.

The following launch defaults are provisional simulation parameters.

| Setting | Default |
| --- | --- |
| `scan_samples` | 721 beams over 360°, approximately 0.5° apart |
| `scan_min_angle`, `scan_max_angle` | −π and +π radians |
| `scan_rate` | 10 Hz in simulation time |
| `scan_min_range`, `scan_max_range` | 0.12 m and 8 m |
| `scan_range_resolution` | 0.01 m |

## Inspect and measure

In terminal 2:

```zsh
cd ~/jethexa_vm/src/toddler_sim
source scripts/session.zsh
mkdir -p evidence/runtime
rosnode list
rostopic info /cmd_vel
rostopic info /jethexa_controller/cmd_vel
rostopic info /jethexa_controller/middle_tf
rosservice call /jethexa/controller_manager/list_controllers
rosservice call /gazebo/get_model_state '{model_name: jethexa, relative_entity_name: world}'
```

In the playroom, after the initial stance settles, run:

```zsh
rosrun toddler_sim check_scan.py | tee evidence/runtime/playroom-scan.txt
rostopic echo -n 1 /simulation/ground_truth/odom
rosrun tf tf_echo odom lidar_visual_link
```

Exit `tf_echo` with **Ctrl+C**. The scan check expects the default sensor
configuration and a fresh centre spawn. It checks scan validity and timestamped
TF, then compares observed returns against the positions of the near foam block
and west wall.

Run one motion trial per fresh launch, with no other velocity publishers.
The supported trial names are `forward`, `backward`, `lateral`, `rotate`,
`disconnect` and `conflict`. Use all six with the baseline and at least
`forward` in the playroom. Change both filenames for each trial so existing
data are retained.

```zsh
setopt PIPE_FAIL
rosrun toddler_sim measure_motion.py forward evidence/runtime/baseline-forward.csv | tee evidence/runtime/baseline-forward.json
```

The diagnostics apply at most 0.04 m/s or 0.18 rad/s and send recovery zeroes
before requesting a Gazebo physics pause. A pause freezes the simulation and
does not count as a measured gait stop. The disconnect trial terminates a
dedicated publisher process, records a three-wall-second gap, then applies
recovery zeroes. The conflict trial sends opposing commands sequentially on the
two inputs to exercise cross-topic overwriting within a gait cycle. The JSON
includes command receipt times and the CSV includes Gazebo and estimated motion
samples. If physics pause fails or a trial is interrupted, press **Ctrl+C** in
terminal 1 immediately to terminate the simulation.

## Shutdown

Press **Ctrl+C** in the terminal that launched Gazebo. Wait for roslaunch to
exit and then run the preflight again before a fresh launch. If needed, inspect
processes with `pgrep -ax rosmaster` and `pgrep -ax gzserver`. Leave unrelated
processes alone.

The manufacturer empty-world entry point is still available from the same
sourced terminal:

```zsh
python3 src/toddler_sim/scripts/check_ports.py && roslaunch jethexa_gazebo jethexa_gazebo.launch gui:=true
```

Use the project baseline launch when the simulation gait node and odometry
relay are needed.

## Runtime validation access

The workspace-write session passed IPv4 and local ROS checks. Gazebo 9 also
needs write access to its per-port directory under `~/.gazebo`, even with
`GAZEBO_LOG_PATH` set. Use a regular VM terminal or approve the simulation
launch when the workspace sandbox denies that directory. See the measured
results and evidence in [TEST_RESULTS.md](TEST_RESULTS.md).
