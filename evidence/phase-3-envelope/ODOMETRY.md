# Practical odometry alternatives

The onboard measurement assumptions remain those in the earlier
[hardware assessment](../phase-3-resumed/HARDWARE_AND_ESTIMATOR.md).
The documented JetHexa variants have a LiDAR and a gyro. Servo position
readback is documented, but synchronized measured leg telemetry at the
required rate and a stock contact sensor interface remain unverified.
The simulator's body and link reference and its contact topics are
evaluation instruments.

| Approach | Inputs and implementation cost | Expected failure mode and qualification scope |
| --- | --- | --- |
| Raw | Existing vendor nominal gait integration. Negligible extra runtime work. | Open-loop errors persist when the robot slips, yaws during translation, or settles after cancel. |
| Offline gain | Three fixed Phase 3 gains, applied in replay. Low cost and no new hardware. | Direction- and profile-dependent. Scaling cannot recover uncommanded sideways motion or yaw. |
| Stance legs | Measured joint angles, URDF forward kinematics and rate gyro. Medium to high integration effort on the physical bus. | Requires trustworthy support. All inferred supports can move together and still pass a residual-consensus test. |
| Raw + gyro | Use the gyro for orientation while integrating raw translation increments. Low complexity after frame, bias and timestamp calibration. | Corrects a yaw estimate. The nominal translation and contact errors remain. Uncorrected gyro bias accumulates. |
| Scan matching | Existing 2D LiDAR, static mounting transform and scan timestamp. The prototype uses local SciPy KD-tree point-to-line alignment between consecutive scans. | Planar tilt, moving returns and poor geometry can defeat registration. No map or loop closure exists in this prototype. |
| Scan + gyro | As above, with the gyro fixing each interval's relative yaw and the scan solving XY. | Gyro timing and drift matter. A low-condition scan update is rejected, and the translation is held. |
| Scan-checked stance | Gate a stance increment against independently registered scan translation in the same initial frame. Use the scan increment when disagreement exceeds 15 mm per scan interval. | It detects disagreement rather than proving slip. Correlated errors can still pass, and the guard requires valid registration. |
| Filtered fusion | An independent candidate node using scan pose increments or velocities and calibrated gyro data. Potentially use stance only after validating its quality. | Needs observation covariances, synchronization, rejection logic, and low-noise offline and live testing. Avoid treating raw pose and raw velocity as independent observations. |

Melodic released both `laser_scan_matcher` and `robot_localization`. Neither
was installed for this trial. The former is a practical next comparison
using the packaged CSM matcher. The latter is a possible 2D fusion
integration after the independent measurements are qualified. Run any
future candidate with TF publication disabled until reviewed.
[ROS Melodic scan matcher release](https://index.ros.org/p/laser_scan_matcher/) · [ROS Melodic robot_localization release](https://index.ros.org/p/robot_localization/)

The prototype uses only `/scan`, the fixed LiDAR mounting offset, optional
gyro samples, and previous scan frames for registration. The scoring code
then interpolates Gazebo body truth to the scan stamps. All estimates are
aligned at the first scored scan. The fixed historical raw gains, stance
and gyro comparisons use the same reference time. Translation and yaw
errors are scored separately. The outputs also record integrated planar
error, valid-update fraction and process CPU per scan match. This is
an offline compute measurement and does not establish live real-time
performance or onboard Jetson cost.

The rank test rejects a single-wall synthetic geometry; the separate
known-transform fixture checks translation and rotation recovery.
No model-state or contact reference is routed to a production estimate.
`/odom/raw` and the existing TF publisher retain authority.

## Held-out replay results

The speed, turn rate and cycle tick target were frozen before seven
independent launches. Five produced usable motion and scan data. The
forward and backward startup denials remain in the held-out manifest.
A separate backward run at the reference heading supplied a sixth
motion trace for checking the estimator across the missing direction.
It is not pooled into the five-run medians.

| Estimate | Median planar endpoint (mm) | Worst planar endpoint (mm) | Median absolute yaw endpoint (rad) | Median integrated planar error (m·s) |
| --- | ---: | ---: | ---: | ---: |
| Raw | 8.2 | 10.2 | 0.0176 | 0.0318 |
| Prior offline gain | 7.8 | 8.8 | 0.0078 | 0.0318 |
| Stance leg | 8.5 | 10.4 | 0.0193 | 0.0341 |
| Raw + gyro | 8.2 | 10.2 | 0.0006 | 0.0326 |
| Scan matching | 11.6 | 14.6 | 0.0022 | 0.0349 |
| Scan + gyro | 10.5 | 13.2 | 0.0006 | 0.0337 |
| Scan-checked stance | 8.5 | 10.4 | 0.0006 | 0.0341 |

Both scan methods accepted all scored updates in these short static
room captures. Per-run median CPU on the five held-out traces ranged
from 2.74 to 3.32 ms per update for scan matching and 1.92 to 2.57 ms
for scan + gyro. Compared with the 10 Hz scan period, there is margin
for a live prototype on this VM. This does not account for ROS
serialization, transport, other processes or physical onboard load.

Scan + gyro improved forward endpoint error from 10.2 to 6.6 mm,
but increased planar endpoint error on the other four original
held-out motion traces. Its value here is independent observation and
much better yaw, with no general translation improvement. On the
reference-heading backward run it produced 10.3 mm endpoint error
versus 0.9 mm for raw. A local conservative motion pulse covers too
little distance to establish long-run drift, moving-person robustness
or a navigation-grade pose output.

The stance-versus-scan gate flagged zero of 238 valid comparisons in
the five original traces and zero of 50 on the reference backward
run. The observed yaw improvement of the guarded estimate comes from
the gyro. These short data do not show reliable detection or rejection
of small accumulated slip. Continue testing scan quality and gyro
orientation in isolation before considering fusion with stance motion.

[Held-out individual scores](scan-heldout/scan-summary.json) ·
[Forward error graph](scan-heldout/heldout-fwdA.svg) ·
[Rotation error graph](scan-heldout/heldout-turnA.svg)
