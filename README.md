# JetHexa toddler simulation

This ROS Melodic package adds a Gazebo 9 playroom, configurable planar LiDAR,
RViz display, reference odometry, supervised simulation motion and bounded gait diagnostics. The manufacturer
packages remain in the existing workspace. See [test results](TEST_RESULTS.md)
for the current verification status and [technical report](TECHNICAL_REPORT.md)
for the controller and TF details.

## Phase 2R realistic playroom

The [approved design and conversion notes](design/phase-2r/ROOM_DESIGN.md)
cover the editable home, source export, Gazebo geometry and asset credits.
The [acceptance report](evidence/phase-2r/ACCEPTANCE.md) covers the original
validation, performance and screenshots. See the [timekeeping follow-up](evidence/timekeeping/REPORT.md)
for the feedback-fault remedy, stable-demo qualification and supervisor diagnostics.

Build a separate catkin overlay over the already built JetHexa workspace.
Keep the overlay and Phase 2R worktree outside the original `src` tree.

```zsh
mkdir -p /tmp/jethexa-phase2r-demo/src
cd /tmp/jethexa-phase2r-demo
[[ -e src/toddler_sim ]] || ln -s ~/jethexa_vm/phase-2r src/toddler_sim
catkin config --extend ~/jethexa_vm/devel --install
catkin build toddler_sim --no-deps
```

Run in each terminal that will access this simulation. Check that the two ports
are free before starting the launch and keep the published ROS and Gazebo
endpoints on loopback.

```zsh
source /tmp/jethexa-phase2r-demo/install/setup.zsh
source /usr/share/gazebo/setup.sh
export TODDLER_SIM_ROS_PORT=17525 TODDLER_SIM_GAZEBO_PORT=17526
export ROS_MASTER_URI=http://127.0.0.1:${TODDLER_SIM_ROS_PORT}
export GAZEBO_MASTER_URI=http://127.0.0.1:${TODDLER_SIM_GAZEBO_PORT}
export ROS_IP=127.0.0.1 GAZEBO_IP=127.0.0.1
export GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
export ROS_HOME=/tmp/jethexa-phase2r-demo/ros ROS_LOG_DIR=/tmp/jethexa-phase2r-demo/ros/log
unset ROS_HOSTNAME
python3 ~/jethexa_vm/phase-2r/scripts/check_ports.py &&
  roslaunch toddler_sim realistic_playroom.launch gui:=true rviz:=true
```

Stop the running launch with Ctrl+C before switching variants:

```zsh
roslaunch toddler_sim realistic_playroom.launch variant:=hazard_test gui:=true rviz:=true
roslaunch toddler_sim realistic_playroom.launch variant:=standard fallen_chair:=true
roslaunch toddler_sim playroom.launch gui:=true rviz:=true
```

The standard variant starts with no hazard props. The hazard preset starts
with six. Override any of `scattered_toys`, `fallen_chair`, `loose_cable`,
`small_object_cluster`, `hot_liquid_proxy` and `sharp_object_proxy` with
`:=true` or `:=false`. The regular start pose is `(-0.15, -1.00)` m, facing
north. Headless is the default. Motion still uses the supervised interface
described below. The original basic-room geometry check is specific to
`playroom.launch`.

## Monitor a movement experiment

Use the Phase 2R [overlay build and environment commands](#phase-2r-realistic-playroom)
above to rebuild `toddler_sim` and start the realistic playroom with
`gui:=true`. If that isolated playroom is already open, leave it running.
In a second VM terminal, source the same overlay and export the same two
loopback endpoints. Wait for the robot to settle and keep the floor
around it clear. The monitor obtains the manual lease and cancels it.

```zsh
source /tmp/jethexa-phase2r-demo/install/setup.zsh
source /usr/share/gazebo/setup.sh
export ROS_MASTER_URI=http://127.0.0.1:17525
export GAZEBO_MASTER_URI=http://127.0.0.1:17526
export ROS_IP=127.0.0.1 GAZEBO_IP=127.0.0.1
unset ROS_HOSTNAME

rosrun toddler_sim monitor_experiment.py forward --duration 1.4 --speed 0.04
```

The four modes are `forward`, `backward`, `sideways` (body left), and
`turn` (positive yaw). Enter a positive speed magnitude in m/s for
translation or rad/s for turning. Use 0.1–2.0 simulation seconds for
`--duration`. The limits are 0.04 m/s and 0.18 rad/s, subject to the
active supervisor configuration. Run one command at a time. Ctrl+C
requests cancellation when the monitor has the lease and saves available
data. In an emergency, call `rosservice call /motion/estop` from the
sourced terminal.

The terminal prints a unique UTC-timestamped folder under
`~/jethexa_experiments`. Use `--output /path/to/folder` to change the
parent. Start with `report.json` for the verdict and event times and
`command_vs_actual.png` for a visual overview. The CSV files hold the
measured streams and event markers. PNG rendering uses the VM's installed
Matplotlib through `/usr/bin/python2`. The recorder uses Python 3.
The optional `--plot-python` flag selects another interpreter with
Matplotlib.

See the [experiment report and measured examples](evidence/experiment-monitor/REPORT.md)
for metric definitions, validation evidence and interpretation.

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
rostopic info /motion/manual/cmd_vel
rostopic echo -n 1 /motion/status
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

## Supervised motion

The default baseline and playroom launches start disarmed. The supervisor
owns the gait controller in its process. ROS carries stamped inputs and
operator requests to the supervisor.

| Interface | Use |
| --- | --- |
| `/motion/manual/cmd_vel` | Manual `geometry_msgs/TwistStamped` input. |
| `/motion/navigation/cmd_vel` | Reserved navigation input with authorization disabled by default. |
| `/motion/following/cmd_vel` | Reserved following input with authorization disabled by default. |
| `/motion/authorize_manual`, `/motion/authorize_navigation`, `/motion/authorize_following` | Acquire the single motion lease using `std_srvs/Trigger`. |
| `/motion/cancel` | Revoke the lease and request a native gait stop. A fresh all-zero planar command from the active publisher has the same meaning. |
| `/motion/estop` | Latch an emergency stop and revoke motion authorization. |
| `/motion/reset` | Clear a latch after a healthy standing hold. Call the source's authorization service separately. |
| `/motion/status` | Latched JSON state and transition reason, including simulation and monotonic wall times. |

Emergency stop and faults take precedence over motion. Cancel and expiry
revoke authorization. The first explicit authorization acquires the lease
and the first fresh publisher owns it. Other source topics have no
preemption rights. A second publisher on the selected input faults the lease
if it sends a fresh command. Send increasing ROS simulation timestamps from
the active publisher, with X/Y in m/s and yaw in rad/s relative to the body.
Configure the 0.5 s dual-clock command timeout, 0.04 m/s planar magnitude cap,
0.18 rad/s yaw cap and 0.8 s gait cycle in
[`config/motion.yaml`](config/motion.yaml).

`rostopic echo -n 1 /motion/status` shows the current state. A feedback or
clock-reset latch retains its `fault_detail` during subsequent transitions.
Authorization denials return JSON in the Trigger response's `message` with
the applicable `reasons`, health ages, and standing checks. The timing
parameters are under `/jethexa_controller`.

The default launch exposes no vendor velocity, traveling, pose or action
ingress. The lease is task-level arbitration on the isolated ROS 1 graph.
Anyone with graph access can issue operator service requests or publish to
Gazebo joint topics. Keep the graph local to the simulation.

For a single bounded development trial, start a fresh supervised launch
and use a unique output prefix.

```zsh
mkdir -p evidence/runtime
rosrun toddler_sim qualify_motion.py forward evidence/runtime/phase3-forward
```

To start a fresh launch for every repeat, shut down the interactive launch,
then run the suite from the package directory.

```zsh
scripts/qualify_suite.zsh evidence/runtime/phase3
scripts/summarize_phase3.py evidence/runtime/phase3
```

The suite retains compressed JSON Lines feedback, per-trial results,
client and launch logs, and a manifest. It invokes Gazebo services only
on a local simulation master. The criteria are in the
[development protocol](evidence/phase-3/PROTOCOL.md).

For Phase 1–2 reproduction, explicitly start the project launch with
`legacy_gait:=true` and run `measure_motion.py`. That mode exposes the
vendor command inputs and reproduces the original recovery-zero procedure.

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

## Phase 3 supervised qualification demos

Build from the VM workspace in Zsh with ROS Melodic and Gazebo 9.

```zsh
cd ~/jethexa_vm
source /opt/ros/melodic/setup.zsh
catkin build toddler_sim --no-deps
cd src/toddler_sim
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source scripts/session.zsh
python3 scripts/check_ports.py
roslaunch toddler_sim realistic_playroom.launch gui:=true rviz:=true stance_candidate:=true
```

Use the same isolated ports in another Zsh terminal. Wait for an idle
supervisor with a clear latch, then run a bounded forward demo.

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source scripts/session.zsh
rostopic echo -n 1 /motion/status
rosrun toddler_sim monitor_experiment.py forward --duration 1.4 --output ~/jethexa_experiments
```

The monitor's historical charts compare raw odometry with Gazebo. To
record the candidate, contact and joint channels in the qualification
format, start a fresh launch and use the automated runner. The demo
starts from the realistic playroom's default entrance.

```zsh
mkdir -p evidence/runtime
scripts/qualify_suite.zsh evidence/runtime/demo-candidate trial forward-1 forward 1.4 realistic_playroom stance_candidate:=true contact_capture:=true
scripts/evaluate_qualification.py evidence/runtime/demo-analysis evidence/runtime/demo-candidate
```

Run the automated command after shutting down the interactive launch on
those ports. The optional candidate has no TF publisher and appears on
`/odom/stance_candidate`. Preserve the default 40 mm gait lift for normal
demos. See the [resumed Phase 3 evidence](evidence/phase-3-resumed/README.md)
for the controlled comparison and fault results.

## Phase 3 operating-envelope refinement

The speed/phase commands below are bounded development demonstrations.
The production gait, limits and odometry authority retain their original
settings. For supervised visual testing, start the realistic playroom
with `gui:=true rviz:=true`, then run the monitor in the separately sourced
Zsh terminal after the supervisor has confirmed idle.

```zsh
rosrun toddler_sim monitor_experiment.py forward --speed .02 --duration .79 --output ~/jethexa_experiments
```

For an independent headless pulse and LiDAR capture, shut down that
interactive launch on the isolated ports first. Use a unique output
directory. The pulse tool cancels at a bounded gait-tick target and
still relies on the normal motion supervisor.

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source scripts/session.zsh
mkdir -p evidence/runtime
TODDLER_TARGET_GAIT_TICKS=32 TODDLER_CAPTURE_SCANS=true TODDLER_STANCE_CANDIDATE=true scripts/qualify_suite.zsh evidence/runtime/envelope-demo envelope demo,forward,.02,.09,1.4,1.57
python3 scripts/replay_scan_odometry.py evidence/runtime/envelope-replay evidence/runtime/envelope-demo/demo.jsonl.gz
```

For a clock or controller fault, use the explicit guarded restart
procedure. It keeps a recovery latch on the fresh launch until healthy
standing is verified and an operator resets it. Reset leaves motion
disarmed. [Recovery procedure and commands](evidence/phase-3-envelope/RECOVERY.md)

## Phase 4 · SLAM and indoor mapping

Use [the Phase 4 demo guide](PHASE4_DEMO.md) to build the user-owned
Gmapping overlay, launch Gazebo and RViz, issue supervised pulses,
and save or reopen a map. The production default uses raw odometry.
The gyro and Gazebo-truth choices are exclusive inputs on fresh
diagnostic launches. See [Phase 4 evidence](evidence/phase-4/README.md)
for the measured maps and comparisons.

### Phase 5 localization

The simulation-only `localization.launch` starts AMCL against the saved
Phase 4 maps, with raw odometry as its default. See the
[personal AMCL walkthrough](PHASE5_DEMO.md) and
[Phase 5 evidence](evidence/phase-5/RESULTS.md).

### Phase 6 navigation

`navigation.launch` provides isolated NavFn and DWA diagnostics with
the Phase 5 maps and AMCL. The stationary and idealized reference demos
are described in the [Phase 6 walkthrough](PHASE6_DEMO.md). See the
[qualification evidence](evidence/phase-6/RESULTS.md).

### Phase 6 refinement

The isolated navigation guard checks the swept leg envelope and validates
diagnostic velocity against current planning, scan and pose inputs. See the
[refinement evidence](evidence/phase-6-refinement/RESULTS.md),
[personal demonstration](PHASE6_REFINEMENT_DEMO.md), and
[proposed Phase 7 contracts](PHASE7_INTERFACES.md).

### Phase 7 isolated following

The [following implementation and interfaces](PHASE7_FOLLOWING.md) use a
labelled synthetic target and the guarded planar reference. See the
[demonstration](PHASE7_DEMO.md) and
[recorded runs](evidence/phase-7/RESULTS.md).

## Phase 8 human–robot interaction

Phase 8 adds offline speech commands and WAV synthesis, prioritized responses, and structured caregiver events. Tests used synthetic speech and isolated reference navigation, with a separate stationary Gazebo check. Phase 3 motion qualification remains incomplete.

[HRI design](PHASE8_HRI.md) · [Personal demonstration](PHASE8_DEMO.md) · [Measured results and evidence](evidence/phase-8/RESULTS.md)

## Phase 9A software integration

The integrated reference, stationary, CV interface, offline HRI and disarmed Gazebo modes preserve the Phase 3 motion limitations. Use a separate loopback master for each mode.

[Integrated architecture and results](PHASE9A_REPORT.md) · [Personal demonstration](PHASE9A_DEMO.md) · [Recorded attempts](evidence/phase-9a/attempts.csv)

## Phase 9A.1 integration readiness

[Team handover and regression scope](PHASE9A1_HANDOVER.md) · [Deployment and dependency inventory](docs/phase-9a1/DEPLOYMENT.md) · [Failure recovery matrix](docs/phase-9a1/RECOVERY_MATRIX.md)

## Optional Phase 9A.3 animated toddler demonstration

See the [launch guide](docs/phase-9a3/QUICKSTART.md), [implementation notes](docs/phase-9a3/IMPLEMENTATION.md), and [asset credits](docs/phase-9a3/ASSET_LICENSES.md).

[Phase 9A.3 verification and media](evidence/phase-9a3/REPORT.md).
