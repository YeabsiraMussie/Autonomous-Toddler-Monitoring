# Physical measurement compatibility and stance odometry

This assessment uses the checked-in simulation source and manufacturer
documentation. Physical hardware was not connected or tested.

| Measurement | Simulation | Documented physical JetHexa | Qualification dependency |
| --- | --- | --- | --- |
| Body yaw rate | Opt-in Gazebo rate gyro on base_link, sampled at 100 Hz with configured noise | The Jetson Nano edition documents its MPU6050 gyro. The newer controller documentation identifies a QMI8658 IMU. | Identify the board revision, rotate calibrated gyro output into base_link, and verify timestamping, bias and latency. |
| Joint position | Gazebo controller joint states provide actual simulated positions and velocities | The Nano expanded lesson demonstrates bus-servo position readback. Newer platform docs also specify position feedback. | Verify sustainable, time-stamped 18-leg-joint telemetry and read latency during gait. The vendor JointStatesPublisher in this workspace republishes the controller's joint-state dictionary. That path alone does not establish measured encoder feedback. |
| Foot contact | Optional tibia collision sensors report simulated contact geometry | The reviewed stock descriptions did not establish a dedicated contact stream. | Use kinematic inference as a candidate or qualify additional sensing. Servo feedback is insufficient to label foot contact without separate validation. |
| Model and link truth | Gazebo world pose, velocities, and collision geometry | No analogous stock world-pose source was established. | These topics are evaluation instruments only. External pose reference would be needed for physical qualification. |
| Command and target | Supervisor inputs and Gazebo controller setpoints | The motion stack provides commanded gait and servo targets. | Preserve these as baselines or priors. Their values provide no measurement of ground-relative movement. |

[Hiwonder Nano expansion-board lesson](https://docs.hiwonder.com/projects/JetHexa/en/latest/docs/6_Jetson_Nano_and_Jetson_Nano_Expansion_Board_Lesson.html) · [Hiwonder Nano servo readback lesson](https://docs.hiwonder.com/projects/JetHexa/en/latest/docs/13_Expanded_Lesson.html) · [Hiwonder newer JetHexa hardware manual](https://wiki.hiwonder.com/projects/JetHexa/en/latest/docs/1.%20JetHexa%20User%20Manual.html)

## Candidate design

The candidate uses the URDF chains to compute body-frame translation of six
foot endpoints from measured joint angles. It rotates the new footprint by
the integrated gyro yaw increment. A foot judged stationary would imply a
body shift equal to the old footprint minus the rotated new footprint. The
prototype chooses low feet at both ends of a sample, requires at least three
agreeing shifts, and uses the median displacement. It holds translation and
publishes a degraded flag when support is insufficient. It rejects timing
gaps and clears its prior on a clock rollback. No Gazebo model, link or
contact ground truth enters the estimator. The simulation gyro plugin
supplies rate only to the algorithm.

The prototype assumes near-level body attitude and uses geometric endpoint
locations. It has no direct hardware contact gating, no calibration for gyro
bias, and no slip observer. Agreement between feet can occur while they slip
together. The covariance is deliberately large and is not a calibrated
uncertainty model. Quality output records measurement validity, support count
and callback CPU sample. On Python versions without thread_time, CPU is
process time and includes any concurrent callback work.

Candidate data is published on `/odom/stance_candidate` with its own parent
frame. `/odom/stance_quality` gives instrumentation. The candidate broadcasts
no TF. Existing raw odometry and offline diagonal gains remain comparators.
The forward integration smoke was used for end-to-end debugging. The
heuristic thresholds were fixed before the held-out profile series and were
not optimized against that series.

## Held-out candidate performance

These are independent starts with fixed estimator settings and the original
gait. The forward integration smoke is reported separately. A backward
attempt failed to finish and remains in the record. Both completed lateral
runs are shown. Single-run profiles provide a development comparison with
limited repeatability evidence.

| Held-out profile | Planar endpoint raw / gain / candidate (mm) | Absolute yaw endpoint raw / candidate (rad) | Valid support updates | Median callback CPU |
| --- | ---: | ---: | ---: | ---: |
| Forward | 21.2 / 8.1 / 25.4 | 0.036 / 0.035 | 98.4% | 1.94 ms |
| Backward | 23.6 / 51.0 / 52.6 | 0.044 / 0.007 | 94.6% | 2.04 ms |
| Lateral A | 11.9 / 7.9 / 16.9 | 0.013 / 0.007 | 96.9% | 1.98 ms |
| Lateral B | 12.6 / 18.8 / 60.6 | 0.031 / 0.007 | 95.9% | 1.92 ms |
| Rotation | 29.9 / 29.9 / 44.0 | 0.171 / 0.010 | 96.5% | 2.29 ms |
| Combined | 25.2 / 20.4 / 13.3 | 0.235 / 0.011 | 99.4% | 2.26 ms |

Yaw sensing improves several profiles. Translation accuracy fails on the
straight forward and backward runs, the second lateral run, and rotation.
The variation between lateral starts is large despite high support-validity
rates. The current kinematic test cannot detect all motion of the inferred
support set against the ground. Next evaluate support classification with
separate contact labels and score simulated support transitions against the
hardware-compatible input set before selecting any new operational estimate.
