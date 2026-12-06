# JetHexa experiment monitor validation

The installed `monitor_experiment.py` ran four fresh supervised trials in
the realistic playroom. The forward trial had the Gazebo GUI open. The other
three ran headless. Each used a 1.4 simulation-second command at 0.04 m/s
for translation or 0.18 rad/s for turning. The pre-existing supervisor and
VMware timekeeping settings were retained. A separate review session on
other ports was left alone.

| Run | Mean / peak planar speed (m/s) | Onset (sim s) | Total path (m) | Physical stop (sim s) | Supervisor idle (sim s) | Stop path (m) | Peak odometry position error (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [Forward with Gazebo](runs/20261206T003435.348130Z-forward/report.json) | 0.0225 / 0.0520 | 0.500 | 0.0599 | 0.900 | 1.330 | 0.0199 | 0.0483 |
| [Backward](runs/20261206T003513.334274Z-backward/report.json) | 0.0285 / 0.0621 | 0.410 | 0.0742 | 0.850 | 1.310 | 0.0184 | 0.0413 |
| [Sideways](runs/20261206T003547.740098Z-sideways/report.json) | 0.0330 / 0.0761 | 0.450 | 0.0746 | 0.800 | 1.300 | 0.0146 | 0.0338 |
| [Turn](runs/20261206T003622.442267Z-turn/report.json) | 0.0204 / 0.0573 | 0.600 | 0.0556 | 0.790 | 1.270 | 0.0135 | 0.0179 |

All four trials observed movement onset, sustained post-cancel stationarity,
and supervisor standing confirmation. Onset is relative to command start.
The two stop times are relative to the cancellation request. The speed
cap applies to the issued command. Measured body speeds can exceed it
briefly due to simulated gait dynamics. The turning run's peak wrapped yaw
error was 0.2932 rad after start alignment. Each JSON records angular speed summaries, joint excursion, timing and
fault data. The source velocities are in the corresponding CSVs.

[Independent calculation checks](validation/calculation-checks.txt) recomputed
pose path, the onset threshold, time-weighted speed, stop time and path, joint
peaks, odometry error and monitor CPU from recorded CSVs. All four generated
seven readable PNGs. The [argument checks](validation/argument-checks.txt)
verified refusal of out-of-range speed and duration at the CLI. The
[validation sequence](validation/sequence.log) records successful exit from
each installed `rosrun` invocation.

## Computational cost

The live recorder used **7.4–8.2% of one logical CPU** across the four
trials, with **65.2–65.6 MiB** peak process RSS. The plot subprocess used
**2.28–2.93 CPU seconds** and **2.75–4.09 wall seconds** after recording
and cancellation. These are process measurements on the 4-vCPU VM.
They do not estimate the change in Gazebo FPS or real-time factor from
adding the monitor. Plotting runs after the motion window.

## Example output

[Forward report](runs/20261206T003435.348130Z-forward/report.json) ·
[Raw ground truth CSV](runs/20261206T003435.348130Z-forward/ground_truth.csv) ·
[Raw odometry CSV](runs/20261206T003435.348130Z-forward/raw_odometry.csv) ·
[Commands CSV](runs/20261206T003435.348130Z-forward/commands.csv) ·
[Joint velocity CSV](runs/20261206T003435.348130Z-forward/joint_velocity.csv) ·
[All four run folders](runs/)

| Forward PNG | What to look for |
| --- | --- |
| [Commanded vs actual](runs/20261206T003435.348130Z-forward/command_vs_actual.png) | Sent body-frame command and measured movement, with all observed transitions marked |
| [Estimated vs actual](runs/20261206T003435.348130Z-forward/estimate_vs_actual.png) | Raw odometry velocity on the same axes as Gazebo |
| [Velocity](runs/20261206T003435.348130Z-forward/velocity.png) | Measured planar speed and signed yaw velocity |
| [Distance](runs/20261206T003435.348130Z-forward/distance.png) | Running sum of measured XY increments |
| [Trajectory](runs/20261206T003435.348130Z-forward/trajectory.png) | Physical path and start-aligned raw odometry |
| [Joint stop velocity](runs/20261206T003435.348130Z-forward/joint_stop_velocity.png) | All 18 joint velocities with ±0.10 rad/s stillness limits |
| [Odometry error](runs/20261206T003435.348130Z-forward/odometry_error.png) | Planar position error and signed wrapped yaw error |

## Measurement definitions

- `wall_s` is monotonic time in seconds on the VM. `sim_s` is the ROS clock
  at receipt or event creation. `stamp_sim_s` is the ROS header time when
  the channel has a stamp. Graphs are in simulation seconds, relative to
  command start. Physical event delays use observed receipt times.
- Actual velocity and pose come from Gazebo reference odometry. Estimated
  velocity and pose come from `/odom/raw`. The command log records requests
  sent through `/motion/manual/cmd_vel`. Speed averages are time-weighted
  over the sampled command interval. Total distance is the planar path
  from the last pre-command sample through the post-cancel observation.
- Movement onset uses the existing 5 mm planar displacement or 0.02 rad yaw
  threshold. Physical stationarity uses the existing qualification
  criterion with planar speed below 0.02 m/s, angular speed below 0.10 rad/s,
  all joint speeds below 0.10 rad/s, a stable body posture and a sustained
  0.5 simulation-second tail. Stop distance is the measured path from the
  last body sample at cancellation to the first sample in that stable tail.
- Supervisor confirmation is a separate idle transition after cancellation,
  with the lease released and no latch. The final joint target and velocity
  check also contributes to the standing result. `PASS` requires observed
  movement, cancellation, validated standing and no observed fault. An
  incomplete measurement can be `INCONCLUSIVE`. Blank or null measurements
  are unavailable. There is no pass threshold for odometry accuracy.
- Position and orientation comparison is planar XY and yaw. The first
  matched pose establishes a common origin and heading. Raw estimates are
  interpolated only between stamps no more than 0.20 simulation seconds apart,
  with no extrapolation. This reports relative drift from the start.

[Build, launch, and usage instructions](../../README.md#monitor-a-movement-experiment)
