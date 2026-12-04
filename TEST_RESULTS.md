# Test results

## Phase 1 and 2 runtime validation

The workspace-write session created and bound IPv4 TCP and UDP sockets,
exchanged data over TCP loopback, and enumerated IPv4 addresses on `lo`,
`ens33`, and `ens37`. A fresh ROS core accepted a parameter write/read and
returned an XML-RPC reply from `/rosout` over loopback. The default experiment
ports already had listeners. The trials used ROS port 15425 and Gazebo port
15426. A scoped approval allowed Gazebo to write under `~/.gazebo` and open
RViz. The platform remained Ubuntu 18.04.6, ROS Melodic and Gazebo 9.

The first baseline spawn exposed an `AttributeError` in the package's
scheduling wrapper. It replaced the gait module's `os` reference with an
object that lacked `getpid()`, so the gait thread exited before requesting
`renice`. The project wrapper now forwards `getpid()`. After the fix,
the gait process logged that it skipped privileged scheduling and all trials
required live changing joint targets from that process.

### Locomotion and command latency

Each row represents a fresh launch with JetHexa spawned and 19 running
controllers. The baseline includes the manufacturer empty-world launch.
Both velocity topics reached `/jethexa_controller`, which published the
observed Gazebo joint command. Gazebo published `/jethexa/joint_states` to
the state publisher.

Translation and yaw are relative to each trial's initial body pose. Latency
starts at the motion recorder's first command receipt. The body column is the
first sample to exceed 5 mm translation or 0.02 rad yaw. The raw estimate
column is the first nonzero applied twist seen in the paired odometry samples.
These are simulation-time measurements from one trial per mode.

| Trial | Gazebo Δx, Δy, Δyaw (m, m, rad) | Body onset (s) | Raw twist onset (s) |
| --- | ---: | ---: | ---: |
| Baseline forward | (0.056, 0.014, -0.067) | 0.68 | 0.04 |
| Baseline backward | (-0.092, 0.004, -0.077) | 0.25 | 0.06 |
| Baseline lateral | (-0.001, 0.093, 0.001) | 0.32 | 0.04 |
| Baseline rotate | (-0.013, -0.005, 0.132) | 0.31 | 0.05 |
| Baseline disconnect | (0.240, 0.005, 0.085) | 0.22 | 0.06 |
| Baseline conflict | (-0.005, 0.037, 0.077) | 0.23 | 0.07 |
| Playroom forward | (0.108, 0.038, -0.074) | 0.65 | 0.05 |

The pre-command drift peaked at 0.11 mm and 0.0012 rad across trials.

### Stopping after recovery zero

The stop criterion requires planar speed below 0.02 m/s and absolute yaw
rate below 0.10 rad/s for at least the final 0.5 simulation seconds. Path
length sums planar steps from the model sample nearest recovery zero. The
recorded-window path includes motion through the final sample. A physics
pause caps each trial.

| Trial | Post-zero capture (s) | Stop time (s) | Net / path to stop (m) | Net / path to final sample (m) |
| --- | ---: | ---: | ---: | ---: |
| Baseline forward | 3.41 | Unobserved | — | 0.053 / 0.121 |
| Baseline backward | 3.61 | 3.08 | 0.107 / 0.141 | 0.107 / 0.144 |
| Baseline lateral | 3.19 | Unobserved | — | 0.103 / 0.123 |
| Baseline rotate | 3.19 | Unobserved | — | 0.007 / 0.070 |
| Baseline disconnect | 3.43 | Unobserved | — | 0.125 / 0.159 |
| Baseline conflict | 3.12 | Unobserved | — | 0.088 / 0.154 |
| Playroom forward | 2.50 | Unobserved | — | 0.114 / 0.136 |

### Raw odometry error

Raw odometry and Gazebo displacements are expressed in their respective
initial planar frames. Error is raw estimate minus Gazebo. Pairing the latest
raw odometry with each headerless model callback introduces sampling skew.

| Trial | Raw Δx, Δy, Δyaw (m, m, rad) | Error (m, m, rad) |
| --- | ---: | ---: |
| Baseline forward | (0.080, 0.000, 0.000) | (0.024, -0.014, 0.067) |
| Baseline backward | (-0.080, 0.000, 0.000) | (0.012, -0.004, 0.077) |
| Baseline lateral | (0.000, 0.080, 0.000) | (0.001, -0.013, -0.001) |
| Baseline rotate | (0.000, 0.000, 0.360) | (0.013, 0.005, 0.228) |
| Baseline disconnect | (0.160, 0.000, 0.000) | (-0.080, -0.005, -0.085) |
| Baseline conflict | (0.000, 0.000, 0.000) | (0.005, -0.037, -0.077) |
| Playroom forward | (0.080, 0.000, 0.000) | (-0.028, -0.038, 0.074) |

During the disconnect trial, the body moved another 0.123 m forward and
turned −0.059 rad between publisher termination and recovery zero, a gap
of 2.57 simulation seconds. Raw odometry continued to report +0.04 m/s
through the gap and reached zero 1.62 simulation seconds after recovery
began. During the conflict trial, the public topic requested +0.04 m/s
and the private topic then requested −0.04 m/s. Relative to the first
receipt, raw odometry reported +0.04 m/s at 0.07 s, −0.04 m/s at 2.33 s,
and zero at 4.48 s. Recovery zero first reached the recorder at 2.29 s.
The near-boundary command arrival makes the observed switch specific to this
run. The two opposite integrations cancelled while Gazebo ended 0.038 m
laterally offset and 0.077 rad rotated.

### Furnished playroom, LiDAR and TF

Gazebo reported the floor, walls, sofa, toy shelf, small table, foam block,
toy bin, foam step, and JetHexa. Before motion the model was within 2 mm of
the room centre. The forward trial advanced 0.108 m along the initial
heading with 0.038 m of lateral drift.

The `sensor_msgs/LaserScan` stream contained 721 rays in `lidar_visual_link`
with advancing simulation stamps and valid ranges. The geometry check read
1.212 m for the foam block (expected 1.213 m) and 2.478 m for the west wall
(expected 2.477 m). One adjacent scan pair was 0.110 simulation seconds apart.
A separate 21-scan window averaged 10.10 Hz in simulation time. The
[RViz capture](evidence/phase-1-2/playroom-rviz.png) shows the robot and
scan returns aligned in `odom`.

| Live edge | Topic | Sole publisher observed |
| --- | --- | --- |
| `odom → base_link` | `/tf` | `/jethexa_controller/jethexa_tf` |
| `base_link → body_link` | `/tf_static` | `/robot_state_publisher` |
| `body_link → lidar_visual_link` | `/tf_static` | `/robot_state_publisher` |

The full `odom → lidar_visual_link` lookup succeeded at scan stamp 17.62 s.
`/odom/raw` was live with frames `odom` and `base_link`. Gazebo reference
odometry was live with frames `gazebo_world` and `jethexa_gazebo_model`.
The observed TF edges came from the vendor relay and state publisher.

The [capture directory](evidence/phase-1-2/) contains the trial JSONs
with controller names, timestamped command receipts and joint targets.
The compressed CSVs contain model pose, speed and the latest raw odometry
sample. The two `connections.txt` captures show the ROS graph and spawn state.
The scan and TF text captures contain the geometry and timestamp checks.

## Observed in the development environment

| Check | Evidence |
| --- | --- |
| Environment | Ubuntu 18.04.6 LTS, ROS Melodic workspace, Gazebo 9.0.0. |
| Build | `catkin build toddler_sim --no-deps` completed for the new package, with eight other packages skipped and no build warnings. |
| Launch parsing | `roslaunch --nodes` listed the expected baseline and playroom nodes, including the optional Gazebo GUI and RViz when requested. |
| SDF parsing | The installed SDFormat library parsed the custom world and converted both expanded URDFs. The vendor baseline converts to a dynamic model. The playroom conversion retains the ray sensor, plugin, topic, frame, range, angle settings and mount. |
| Sensor plugin | The local plugin file exists. Its RayPlugin dependency is supplied by the Gazebo 9 plugin directory when Gazebo's environment is sourced. |
| Vendor generator probe | Both 40 mm/s and zero velocity reached cycle boundaries at phases 100 and 200. Peak output foot lift was 39.986 mm and 39.245 mm respectively. This measured generated targets without Gazebo physics. |
| Script syntax | Python 3 compiled all scripts. Python 2 compiled the reference odometry and scan-check scripts. |
| Manufacturer source | All work was confined to the new package, generated catkin build metadata and temporary diagnostics. The manufacturer launch is included unchanged. |

## Initial runtime acceptance attempt

| Criterion | Result |
| --- | --- |
| Repeatable launch and Gazebo spawn | Blocked before ROS master startup |
| Joint controllers running and high-level gait operation | No runtime evidence |
| Topic connectivity and sole live TF authority | No runtime evidence |
| Forward, backward, lateral, rotation and playroom movement | No measured displacement or yaw |
| Zero command, publisher termination and opposing inputs | No runtime evidence |
| Command-to-motion latency and stop time/distance | No measurements |
| Command-integrated odometry versus Gazebo pose | No measured error |
| Valid scan, simulation timestamps, wall and obstacle returns, RViz | No runtime evidence |

No ROS or Gazebo processes were observed during the preflight process
inspection. Both the baseline and playroom launches failed in ROS network-interface discovery with
`OSError: [Errno 1] Operation not permitted`. Creating an IPv4 socket for a
loopback-only bind failed with the same permission error. `rosparam get
/use_sim_time` could not communicate with a master. The standalone `gz sdf`
command also failed in `getifaddrs`. The SDFormat library worked directly
without starting Gazebo transport. The first launch attempt before building
also failed to find the package on the workspace package path. Building and
re-sourcing resolved package discovery.

## Reproduce the offline checks

```zsh
cd ~/jethexa_vm/src/toddler_sim
source scripts/session.zsh
roslaunch --nodes toddler_sim baseline.launch
roslaunch --nodes toddler_sim playroom.launch gui:=true rviz:=true
xacro ../jethexa_description/urdf/jethexa.urdf.xacro > /tmp/toddler-baseline.urdf
xacro urdf/playroom.urdf.xacro > /tmp/toddler-playroom.urdf
g++ evidence/sdf_check.cc -o /tmp/toddler-sdf-check $(pkg-config --cflags --libs sdformat)
/tmp/toddler-sdf-check /tmp/toddler-baseline.urdf > /tmp/toddler-baseline-model.sdf
/tmp/toddler-sdf-check /tmp/toddler-playroom.urdf > /tmp/toddler-playroom-model.sdf
/tmp/toddler-sdf-check worlds/playroom.world > /tmp/toddler-playroom-world.sdf
rg -n '<static>|playroom_lidar|libgazebo_ros_laser' /tmp/toddler-*-model.sdf
python3 -m py_compile scripts/*.py
python3 evidence/probe_gait.py
python2 -m py_compile scripts/check_scan.py scripts/reference_odom.py
ldd /opt/ros/melodic/lib/libgazebo_ros_laser.so
```

## Runtime measurement method

The [README](README.md) gives the launch, inspection and data capture commands.
The motion diagnostic waits for a centre spawn, two gait inputs and 19 running
controllers. It records Gazebo model pose and speed and pairs them with the
most recent command-integrated estimate. To interpret the CSV and summary:

- Treat the first 5 mm of translation or 0.02 rad of yaw after first command
  receipt as the motion onset. Compare those thresholds with observed idle drift.
- Interpret stop time as the first model sample after recovery zero with speeds
  below 0.02 m/s and 0.10 rad/s through the end of capture, with at least
  0.5 s of confirmation. A null result means that criterion was not observed.
- Compare the net and cumulative planar distances after recovery zero. Treat
  the end-of-trial physics pause as a safeguard.
- Inspect motion and estimated velocity during the disconnect gap before
  recovery. Compare the signed estimated velocity and model movement against
  the overlapping pending-command windows for the conflict trial.
- Use simulation timestamps for measured latency and error. Command durations
  are bounded by wall time, so check the captured simulation span before drawing
  conclusions about a full gait cycle. Repeat trials on fresh launches if the
  VM runs sufficiently slowly that the sample window misses a gait boundary.

## Historical restricted-session follow-up

Process inventory returned no visible `roscore`, `rosmaster`, `roslaunch`,
`gzserver`, `gzclient`, or `gazebo` processes:

```zsh
ps -eo pid=,comm= | awk '$2 ~ /^(roscore|rosmaster|roslaunch|gzserver|gzclient|gazebo)$/ {print}'
```

The restricted-shell bind preflight returned
`Simulation preflight could not bind loopback TCP: [Errno 1] Operation not permitted`.
The attempted command for the scoped escalation was:

```zsh
zsh -fc 'source scripts/session.zsh && python3 scripts/check_ports.py && roslaunch toddler_sim baseline.launch'
```

Automatic approval rejected the command before execution because this session
sets `sandbox_approval: false`. No approval prompt was shown. A successful
port bind is still required to rule out port conflicts. No simulation was
started and no motion commands were issued during this follow-up.

| Requirement | Acceptance criterion | Follow-up result |
| --- | --- | --- |
| Phase 1 isolated, repeatable startup | Free project ports and two successful fresh launches | No matching processes visible. Port bind and launch blocked. |
| Phase 1 spawn and control | Gazebo reports JetHexa, all 19 configured controllers run, gait commands change joint targets | Blocked |
| Phase 1 ROS connections | Verify both velocity inputs and the joint command and state connections | Blocked |
| Phase 1 forward, backward, lateral, rotation | Signed Gazebo displacement or yaw above idle drift, consistent with each command | All four trials blocked |
| Phase 1 zero velocity | Observe cycle transition, physical joint motion and body position after zero | Blocked. Offline output still shows stepping targets. |
| Phase 1 publisher termination | Measure motion during the bounded disconnect interval and after recovery zero | Trial blocked |
| Phase 1 opposing velocity inputs | Observe which requested direction the controller applies around a gait boundary | Trial blocked |
| Phase 1 latency and stopping | Record onset, stopping time and path distance using the measurement method above | Blocked |
| Phase 1 scheduling and static annotation | Observe wrapper startup and model dynamics live | Blocked. Wrapper and dynamic model conversion were checked offline. |
| Original manufacturer simulation | Original launch starts, spawns JetHexa and runs controllers | Original files preserved. Live check blocked. |
| Phase 2A playroom | Verify room layout and centred spawn, then measure locomotion in the room | World parsed offline. Live checks blocked. |
| Phase 2B scan message and timing | `sensor_msgs/LaserScan` on `/scan`, advancing simulation stamps, frequency near configured 10 Hz in simulation time | Plugin configuration verified offline. Live checks blocked. |
| Phase 2B scan geometry and RViz | In-range wall and obstacle returns within the scan diagnostic tolerance and visible scan aligned with robot | Sensor mount checked offline. Live checks blocked. |
| Phase 2C TF | Timestamped `odom → base_link → lidar_visual_link` lookup and one live authority per edge | Launch wiring checked offline. Live checks blocked. |
| Phase 2C odometry | Capture raw estimate and Gazebo reference, then quantify displacement and yaw error | Blocked |

No numerical runtime measurements are available for this follow-up.
