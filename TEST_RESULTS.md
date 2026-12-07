# Test results

## Resumed Phase 3 acceptance evaluation

The realistic-playroom integration, monitor and candidate were exercised
in Ubuntu 18.04.6, Melodic and Gazebo 9. VMware Tools periodic time sync
was disabled and systemd-timesyncd was active. Catkin built successfully,
the monitor's independent replay verifier passed, and a 721-ray scan
resolved its TF at the scan timestamp. The raw odometry publisher and
production odom TF authority were retained.

### Controlled physical baseline

The realistic entrance baseline comprises **26 attempts** for **25
usable independent starts**, including the successful lateral retry.
Each profile has five usable starts across different initial headings,
request durations and cancel phases. One rotate client returned timeout
during shutdown after writing its complete measurement. It remains in
the client manifest. The principal direction results are medians.

| Profile | Net forward / side (mm) | Peak directional cross-track (mm) | Response (sim s) | Physical stop (sim s / mm) | Supervisor standing confirmation (sim s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Forward | 50.7 / 11.0 | 14.4 | 0.23 | 1.48 / 32.7 | 1.93 |
| Backward | −40.7 / 5.6 | 13.1 | 0.56 | 1.59 / 42.5 | 2.08 |
| Lateral | −0.3 / 48.9 | 6.0 | 0.26 | 1.59 / 37.0 | 2.08 |
| Rotate | 9.4 / 6.6 | — | 0.40 | 1.58 / 34.6 | 2.02 |
| Combined | 29.3 / 36.2 | 11.8 | 0.60 | 1.46 / 33.4 | 1.97 |

All 25 usable baseline starts reached body and leg stationarity.
Only **5 of 25** met both proposed explicit stopping limits of
1.3 sim s and 30 mm. The worst observation was 2.65 sim s and 103.4 mm
in a combined run. Forward median cross-track exceeded 10 mm.
The 1.4 s forward baseline advanced 50.7 mm with 29.2 mm peak cross-track,
so the forward progress target and the trajectory target show different
outcomes. This duration has one realistic baseline run on the resumed
matrix, plus the independent personal observations recorded separately.

The 30 mm single-factor comparison raised forward progress from 53.7
to 65.7 mm at 2.0 s, while increasing its stopping distance from 30.0
to 37.0 mm. At 1.4 s, it reduced cross-track excursion from 29.2 to
19.1 mm, but the stop still exceeded target at 2.24 sim s and 50.2 mm.
The default 40 mm lift is retained.

### Held-out estimator and longer closure

The candidate's yaw errors improved in rotation and combined motion.
Translation exceeded 20 mm on forward, backward, one lateral run and
rotation. One backward attempt did not complete. Six usable candidate
starts are reported, including both lateral starts. Candidate CPU
medians were 1.92–2.29 ms per update on those held-out profiles.

The first out-and-back attempt requested return authorization before the
post-cancel status arrived. The supervisor rejected it in draining.
The corrected runner required the new standing confirmation before
starting the return. On retry, two separately authorized 2 s commands
produced a cumulative body path of 227.2 mm and a physical closure
of 16.5 mm and 0.0022 rad. Raw and candidate planar endpoint errors
were 16.5 and 13.0 mm. Integrated planar trajectory error was
0.121 m·s raw, 0.188 m·s with offline gains and 0.164 m·s for the
candidate. Peak planar errors were 24.1, 36.9 and 29.0 mm respectively.
The candidate improved the endpoint in this run but accumulated more
trajectory error than raw. This is one longer test, and its final physical
stop was 1.33 sim s and 30.5 mm.

### Acceptance

| Gate | Finding |
| --- | --- |
| Build, integration and TF | Met in the exercised headless runtime. Phase 2R tools share the existing supervisor and production TF path. |
| Command and latch containment | Met in the exercised cases. Competing sources, stale and future stamps, and latched commands were rejected. |
| Physical stop envelope | Unmet. Five of 25 realistic baseline runs met both limits. Several lower-lift fault regressions also missed time or distance limits. |
| Feedback and controller recovery | Unmet. Clock rollback lost fresh joint feedback. A restarted position controller failed to restore a verified standing hold. Reauthorization remained blocked in both. |
| Physical tracking | Unmet. Cross-track targets were missed and the 30 mm intervention did not reliably improve the matched outcomes within the stop limits. |
| Independent operational odometry | Unmet. The candidate failed the planar endpoint target in several held-out profiles and increased accumulated trajectory error on the longer test. Production remains on raw odometry. |

The [resumed evidence index](evidence/phase-3-resumed/README.md) links the
85 trial records, including preflight failures, incomplete trials and
retests. There are 49 completed records with applied gait across the various
experiments. Separate CSV tables give individual samples and distribution
statistics. The invalid and interrupted runs remain in the raw evidence.

**Keep Phase 3 open.** Improve verified stopping and qualify recovery
under the target load. Investigate contact and support estimation before
repeating independent odometry qualification. SLAM qualification remains
premature.

## Phase 3 motion safety and odometry qualification

Phase 3 used the Ubuntu 18.04.6, ROS Melodic and Gazebo 9 runtime,
with the vendor empty world as the principal fixture and a separate
furnished playroom run. The [development protocol](evidence/phase-3/PROTOCOL.md)
predefined the criteria. The requested movement magnitudes remained
0.04 m/s and 0.18 rad/s. Phase 3 used 0.7 simulation seconds of input
for the principal tests with a 0.8 s gait period. Phase 1–2 used 0.7 wall
seconds and a 2.0 s gait period.

### Principal stopping trials

A confirmed stop requires the final 0.5 sim seconds after the last
violation to meet the 0.02 m/s planar body, 0.10 rad/s body angular
speed and 0.10 rad/s per-leg-joint speed criteria. Final roll, pitch and
height are checked against the protocol. Reported stop time is the start
of that sustained interval. Confirmation requires another 0.5 sim seconds
of observations.

| Scenario | Expected stop / all attempts | Body and legs stopped / applied gait | Median / max dispatch (wall ms) | Median / max stop (sim s) | Median / max path (mm) | Max yaw / leg excursion (rad) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Forward cancel | 5/8 | 5/5 | 6.3 / 84.3 | 0.85 / 1.17 | 14.1 / 16.2 | 0.063 / 0.344 |
| Backward cancel | 5/8 | 5/5 | 4.1 / 5.7 | 0.84 / 0.87 | 13.2 / 14.2 | 0.058 / 0.310 |
| Lateral cancel | 5/5 | 5/5 | 8.3 / 9.5 | 0.73 / 0.76 | 20.0 / 22.2 | 0.004 / 0.352 |
| Rotation cancel | 5/5 | 5/5 | 8.8 / 53.5 | 0.85 / 1.08 | 9.8 / 13.6 | 0.046 / 0.259 |
| Publisher termination | 5/7 | 6/6 | 479 / 506 | 1.49 / 1.66 | 39.7 / 45.1 | 0.091 / 0.362 |
| Conflicting inputs then cancel | 5/5 | 5/5 | 4.7 / 9.8 | 0.76 / 0.95 | 12.7 / 16.4 | 0.083 / 0.296 |
| Emergency stop | 5/5 | 5/5 | 4.8 / 11.9 | 0.78 / 0.90 | 12.8 / 13.1 | 0.054 / 0.297 |

The timing and excursion columns describe attempts with applied gait and a
measured quantity. The early disconnect fault had already begun draining by
publisher termination, so it has physical stop data and no termination-to-drain
dispatch measurement. The [machine summary](evidence/phase-3/summary.json)
includes sim dispatch and wall stop timing, distribution statistics and
individual incomplete paths. Five starts per mode produced the intended
motion and stop, with 35/43 overall scenario confirmations. Six forward or
backward clients initialized before ROS had set simulation time and sent wall
timestamps. The supervisor rejected their inputs and expired the lease. Those
attempts remain in the denominator. Two disconnect attempts were affected by
a feedback fault or an expiration before publisher termination in concurrent
runs. Retests have distinct directories.

For the baseline, only one of seven trials confirmed a stop with the
older body-only criterion. Baseline backward took 3.08 sim s and 141 mm
after recovery zero. Phase 3 backward maxima were 0.87 sim s and 14.3 mm
after cancel, reductions of approximately 72% and 90%, respectively. Baseline
disconnect advanced 123 mm net during the 2.57 sim s before recovery zero.
Phase 3 used expiry without operator recovery input and all measured
disconnect paths through stop were at most 45.1 mm. Metrics differ between
those disconnect windows. The trial design changed both gait period and
stop mechanism, so the experiment does not isolate their individual effects.
The Phase 3 principal directional body onset ranged from 0.17 to 0.88 sim s
against 0.22 to 0.68 sim s in the baseline set. Two rotational onsets occurred
during gait drain. The shorter gait did not guarantee earlier body motion.

All five conflict trials rejected second authorization and observed zero
subscribers to the legacy velocity topics. Navigation and following traffic
were sent alongside manual commands and produced no opposing applied twist.
All five emergency-stop trials rejected motion while latched, accepted
explicit reset, rejected input while disarmed, then accepted authorization
and bounded motion. Residual movement between the latch and the completed
gait stop remains observable.

### Faults and runtime regression

- After a one-second physics pause, the watchdog entered draining after
  0.472 wall s with only 0.02 sim s elapsed. The loss of fresh feedback
  latched a fault. The physical stop was confirmed after resuming physics,
  at 0.85 sim s and 1.97 wall s from the request.
- Oversized diagonal and yaw inputs were clamped to the configured magnitudes.
  A replay with old stamps could not renew the lease. Expiry dispatched
  after 0.470 wall s, and the body and legs stopped in 1.66 sim s and 41.6 mm.
- Stopping a Gazebo leg position controller produced a latched feedback
  fault in 0.249 wall s. The body ended upright, but its leg excursion
  reached 1.275 rad and the joint-speed window failed. Motion inhibition
  worked and a standing hold could not be verified with that controller
  unavailable.
- The playroom forward trial stopped in 0.81 sim s and 11.0 mm. The
  supervised launch delivered 721 LiDAR rays, correct wall and block
  returns and a transform at the scan timestamp. The captured adjacent scan
  period was 0.100 s. See the [scan capture](evidence/phase-3/lidar-retry/scan.txt).
- The 0.5 s timeout is a workable provisional bound for the normal bounded
  trials. The concurrent four-core VM runs also showed watchdog or
  feedback trips under heavy scheduling delay. The timeout remains
  provisional until availability and fault recovery can be repeated
  under the target workload.

- A backward clock jump revoked authorization and latched in 38 ms wall
  time in the corrected probe. The stand routine ran, but the capture
  contained zero fresh joint-state samples after reset. Reset and
  reauthorization were rejected. An earlier probe saw body and raw
  odometry continue while joint stamps stopped updating. A Gazebo
  relaunch is the supported recovery from this state.

### Preliminary targets for this simulator

| Quantity | Proposed bounded development limit | Basis |
| --- | --- | --- |
| Explicit stop dispatch | At most 100 ms wall | Largest observed explicit dispatch was 84.3 ms under concurrent load. |
| Cancel or emergency stop with all leg controllers available | At most 1.3 sim s and 30 mm to sustained stop | Observed maxima were 1.17 sim s and 22.2 mm. A 0.8 s cycle leaves the remaining allowance for settling. |
| Expiry or publisher termination with all leg controllers available | At most 0.55 wall s to dispatch and 1.8 sim s and 55 mm from request to sustained stop | A 0.5 s lease, plus gait drain and settling. Observed maxima were 0.506 wall s, 1.66 sim s and 45.1 mm. |
| Residual movement and stance | Peak yaw excursion at most 0.12 rad, largest leg excursion at most 0.45 rad, and the sustained posture criterion | Normal principal maxima were 0.091 and 0.362 rad. Controller-loss behavior exceeded the leg limit. |
| Held-out odometry | Median endpoint error at most 20 mm and 0.05 rad in each motion profile, with at least 20% median reduction when raw exceeds those limits | Translation spans tens of millimetres in these profiles and yaw excursions in some modes are small. Test larger bounded displacements before making percentage error a release gate. |

These limits apply to the specified bounded Gazebo trials. They are
engineering development targets and provide no validated toddler-safety
or physical-platform limits.

### Independent odometry validation

The short calibration set and held-out longer set each contributed five
usable trials per profile. Training required 31 attempts, with six unusable
startup-clock trials. Validation required 29 attempts, with four startup,
early-stop or observation failures. The captures retain incomplete
measurements. The tables describe the usable profiles and the machine
summary lists the incomplete cases. Displacements use each stream's
initial body heading as the frame. Values in the first table are medians,
with sample standard deviation in parentheses to show repeatability.

| Profile | Gazebo Δx, Δy (mm) | Gazebo Δyaw (rad) | Raw median Δx, Δy, Δyaw (mm, mm, rad) |
| --- | ---: | ---: | ---: |
| Forward | 25.2 (3.7), 10.4 (5.0) | −0.009 (0.003) | 64.0, 0.0, 0.000 |
| Backward | −23.6 (2.5), 5.3 (1.4) | 0.011 (0.004) | −64.0, 0.0, 0.000 |
| Lateral | −0.3 (0.9), 44.9 (2.7) | −0.000 (0.004) | 0.0, 64.0, 0.000 |
| In-place rotation | −0.2 (3.8), 9.1 (2.8) | 0.042 (0.012) | 0.0, 0.0, 0.288 |
| Combined | 4.3 (2.5), 26.0 (3.5) | 0.018 (0.003) | 37.9, 50.5, 0.288 |

The offline candidate independently scales x, y and yaw by 0.549,
0.885 and 0.166. It was fitted only on the 25 usable short profiles.
Endpoint translation error is the magnitude of the signed planar error.
Yaw angular error is the absolute wrapped difference. Relative error
divides by the magnitude of the measured displacement and is reported
above 5 mm for translation and 0.02 rad for yaw. Peak drift is the
largest raw pose error within the trial window. Held-out median values
are shown below.

| Profile | Linear error raw → fit (mm) | Angular error raw → fit (rad) | Raw relative linear / yaw error | Raw peak drift (mm, rad) |
| --- | ---: | ---: | ---: | ---: |
| Forward | 39.4 → 13.2 | 0.009 → 0.009 | 153% / — | 40.6, 0.064 |
| Backward | 40.6 → 12.2 | 0.011 → 0.011 | 170% / — | 41.1, 0.063 |
| Lateral | 19.1 → 11.7 | 0.005 → 0.005 | 42% / — | 20.3, 0.005 |
| In-place rotation | 10.0 → 10.0 | 0.246 → 0.009 | 100% / 587% | 12.0, 0.268 |
| Combined | 40.8 → 25.6 | 0.270 → 0.030 | 165% / 1,131% (2 trials) | 42.0, 0.272 |

The original rotation trial reported 0.360 rad raw and 0.132 rad Gazebo.
Phase 3 retained the command-integrated estimate and found a 0.246 rad
median raw yaw error in held-out rotations. Different periods and command
durations limit direct cross-phase comparisons. The diagonal candidate
reduces the yaw overestimate strongly and improves the median translation
errors in the profiles that translate. Combined translation remains above
the 20 mm proposed target, while in-place lateral drift and undesired yaw
during straight motion are outside the model's ability to estimate.
The fit is diagnostic only and the live estimate remains raw.

The 0.8 s period quantizes raw integration into 32 mm or 0.144 rad increments
at the tested limits, when a cancellation waits for the current cycle.
Gazebo movement continues during the measured settling interval as raw
twist drops to zero. Body-frame alignment removes fixed axis offsets and
the measured directions agree with the intended axes. Uncommanded
translation in rotation and profile-dependent errors point to contact and
controller dynamics. The captures cannot quantify foot slip independently.
The next estimator experiment should evaluate joint kinematics with contact
qualification and yaw sensing, using Gazebo solely as the independent
reference. These short profiles establish local accumulation and
repeatability. They do not measure longer-run drift.

### Phase 3 acceptance

| Criterion | Result | Evidence |
| --- | --- | --- |
| One authorized source and no project velocity bypass | Met in development trials | 5/5 conflict cases, no legacy velocity subscribers and no opposing applied twist. |
| Expired, delayed and disconnected commands | Partial | The stale replay and wall-clock pause probes passed. Five termination-triggered stops were confirmed in seven attempts. Two additional attempts faulted or expired before the intended termination event under concurrent load. |
| Emergency latch, reset and reauthorization | Met for command gating | All five trials rejected newer commands while latched and while disarmed after reset. Motion resumed after explicit authorization. Physical motion continued during the gait drain. |
| Stops confirmed in every repeated scenario | Unmet | 35/43 expected principal scenario stops. The body-and-legs window held in all 36 applied principal trials, including one prematurely expired trial. |
| Reduced stop time and distance | Met under tested motion and healthy controllers | Baseline backward 3.08 s and 141 mm. Phase 3 worst backward 0.87 s and 14.3 mm. |
| Stable stationary hold | Met with healthy controllers, unmet in fault recovery | Normal stops held the stance. A disabled leg controller prevented confirmation. A clock reset removed fresh joint feedback. |
| Improved independent linear and angular odometry | Partial offline, unmet live | Five usable validation trials per profile. Fixed gains improved several errors, but the combined case missed the translation target and the live estimate remains raw. |
| Preserve simulation and LiDAR TF | Met | Package built with catkin. Both launches parsed, and the playroom scan resolved the complete TF chain at its scan timestamp. |

**Keep development in Phase 3.** Qualify stop recovery from
controller and communication faults and validate a measured-motion odometry
alternative before proceeding to SLAM. No later phase has been started.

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

## Phase 3 operating-envelope refinement

The original thresholds remain in use. At a fixed 0.70 s command,
none of four forward speeds from 0.01 to 0.04 m/s met both proposed
stop limits. The prior 25 starts showed leg speed as the last stop
condition violated in every measured trial. A bounded 32-tick pulse
was more promising than speed reduction alone, but did not qualify
across directions and headings. At the frozen 0.02 m/s and 0.09 rad/s,
three of seven held-out starts met the stop limits and two met both the
stop and minimum-progress checks. Two starts were safely denied.
[Operating envelope](evidence/phase-3-envelope/OPERATING_ENVELOPE.md)

The new guarded-restart procedure repeated clock and controller fault
recovery successfully twice each after valid fault injection. Faults
did not permit an in-place reset. Failed startup holds remain latched.
[Recovery evidence](evidence/phase-3-envelope/RECOVERY.md)

Six independent scan replays included five usable original held-out
starts and one separately reported backward reference run. Gyro-assisted
raw improved yaw while preserving raw translation. Scan plus gyro
showed independent yaw and translation observability in the static room,
but increased median planar endpoint error from 8.2 to 10.5 mm over
the original five usable starts. No production TF or odometry authority
changed. [Odometry results](evidence/phase-3-envelope/ODOMETRY.md)

**Phase 3 remains open.** The test data support continued stationary
monitoring and bounded supervised motion development. They do not
qualify reliable navigation or readiness for SLAM qualification.

## Phase 4 SLAM and indoor mapping

Eight of twelve launch attempts completed bounded movement with actual
Gmapping maps. Raw, experimental gyro and simulation truth modes each
completed in both rooms. Raw mode also repeated independently in
both. The raw repeats agreed on 100% of simple-room and 99.9% of
realistic-room occupied samples at 0.12 m tolerance. Each mode retained
one odometry TF authority and one map TF authority. A saved-map replay
loaded at the expected frame and 0.05 m grid scale.

Mapping near the start established room dimensions, exterior wall
segments, and visible obstacles. It left much of the doorway and
occluded furniture space unknown. The short course does not qualify
long-run drift. All 32 completed pulses verified standing, while
three exceeded the earlier Phase 3 time or distance targets. Phase 3
remains unqualified. The evidence supports simulation-only Phase 5
localization development under the existing supervised restrictions.
[Details, maps and raw captures](evidence/phase-4/README.md)

## Phase 5 localization

The [Phase 5 report](evidence/phase-5/RESULTS.md) records the frozen maps,
truth alignment, stationary and movement results, recovery trials and
computational measurements. Every attempted run has a capture or a
failure record. The Phase 4 result remains eight completed mapping
attempts of twelve, with all 32 completed pulses reaching verified
standing and three exceeding the earlier stopping targets. Neither Phase 4
mapping nor Phase 5 localization closes the Phase 3 motion qualification.

## Phase 6 navigation

See the [Phase 6 results](evidence/phase-6/RESULTS.md) for planning
latency, clearance, velocity traces, costmap response, reference outcome
and unresolved cases. Every JetHexa-side experiment in Phase 6 was
stationary. The Phase 3 locomotion, stopping, fault recovery and odometry
qualification remains open.

### Phase 6 reliability refinement

The [refinement report](evidence/phase-6-refinement/RESULTS.md) records
replayed paths, matched directional probes, synthetic diagnostics,
the isolated closed loop and the standing Gazebo isolation check.

## Phase 7 following

See the [Phase 7 evidence](evidence/phase-7/RESULTS.md) for commissioning
and held-out runs, cancellation and acquisition timing, reference
clearance and the standing JetHexa graph. The short nominal virtual
reposition succeeded in each room. Longer routes, unrepresented
obstacles and physical motion remain unqualified.

## Phase 8 human–robot interaction

Phase 8 adds offline speech commands and WAV synthesis, prioritized responses, and structured caregiver events. Tests used synthetic speech and isolated reference navigation, with a separate stationary Gazebo check. Phase 3 motion qualification remains incomplete.

[HRI design](PHASE8_HRI.md) · [Personal demonstration](PHASE8_DEMO.md) · [Measured results and evidence](evidence/phase-8/RESULTS.md)
