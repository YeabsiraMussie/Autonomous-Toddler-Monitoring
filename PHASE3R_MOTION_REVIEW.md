# Phase 3R motion repair investigation

## Checkpoint and scope

The [upload audit](evidence/phase-3r/UPLOAD_AUDIT.md) and [verified GitHub refs](evidence/phase-3r/pre-repair-remote-refs.txt) record the backup gate. The immutable-by-policy backup ref and annotated tag resolve to Phase 8 commit `767c1bc7017b0f63368f2046369b724174de0225`. A fresh SSH clone passed connectivity, every ref comparison and representative archive checks. Both the original local bundle and the separate tagged bundle passed their recorded SHA-256 checks. The repository default branch remained `backup/shutdown-evidence`. GitHub rule settings were unavailable through the connected integration and were left untouched. The recovery guide includes both local and SSH sources. [Recovery guide](evidence/phase-3r/REMOTE_RECOVERY.md)

This branch adds only diagnostic tooling, a delayed-spawn fixture using the original vendor world, and evidence. The manufacturer packages, controller and supervisor behavior, safety limits, odometry authority and Phases 4–8 launches retain their original source. The Bionic, ROS Melodic and Gazebo 9 baseline built in an independent install overlay. VMware periodic time synchronization remained disabled and systemd-timesyncd remained active.

## What stops late

The 25 original usable realistic-room samples include the lateral retry. The new interval analysis combines the archived request marker, draining/standing/idle state transitions, and the original sustained-stop result. The original criterion is the first body sample after the last observed threshold violation, with another 0.5 simulation seconds on both streams. Limits are planar body speed below 0.02 m/s, angular body speed below 0.10 rad/s, every measured leg joint below 0.10 rad/s, final roll and pitch below 0.10 rad, and height within 30 mm of initial stance. Paths sum horizontal increments from request to that sample. Supervisor idle is a separate observation.

| Interval | Median sim s | P95 sim s | Worst sim s |
|---|---:|---:|---:|
| Stop request to draining | 0.00 | 0.03 | 0.06 |
| Draining to standing request | 0.68 | 1.42 | 1.49 |
| Standing request to physical stationarity | 1.05 | 1.42 | 1.60 |
| Physical stationarity to supervisor idle | 0.46 | 0.50 | 0.51 |
| Stop request to physical stationarity | 1.58 | 2.62 | 2.65 |

Leg velocity was the last violation in 25/25 cases. The standing transition took longer than the gait drain in 18/25. Physical stopping path median/P95/worst was 34.6/58.5/103.4 mm. Receipt timestamps limit fine timing attribution. The standing event marks issuance of the native stance request. It is not a direct measurement of the joint command reaching the actuator. These observations isolate the main downstream interval without establishing a single physical cause. [Intervals CSV](evidence/phase-3r/analysis/stop-intervals.csv) · [Actual interval graph](evidence/phase-3r/analysis/stop-intervals.svg) · [Historical protocol](evidence/phase-3/PROTOCOL.md)

### Source-level findings

- `jethexa.py` integrates the active command parameters in nominal 20 ms increments. The method never observes the measured joint or body displacement. This explains why estimated translation cannot account for slip, stance settling, or unexpected yaw. The estimated direction and measured direction can differ, and the sign of aggregate displacement error can vary by interval.
- The native gait takes an active generator to a cycle boundary. `cmd_vel` manufactures a new velocity generator even when its translation and rotation are zero. Native `Traveling.gait=0` requests generator termination and then a stance, which the diagnostic uses for each bounded command. The supervisor revokes the lease first, uses the nonblocking vendor stop operation, and defers stance until the generator reports stopped. Positions and yaw continue to evolve during drain. [Hiwonder ROS 1 gait documentation](https://docs.hiwonder.com/projects/JetHexa/en/latest/docs/7_Standard_Motion_Control_Lesson.html)
- The vendor simulation `x_joint_control.py` publishes position commands to effort position controllers. The servo command duration is used by the physical-side path, while simulated actuator topics carry one position scalar. The supervisor's half-second stance argument consequently does not establish a measured half-second simulated interpolation. A rapid target change and long PID/contact settling are plausible contributors. A smooth replacement trajectory would need validation of support and posture after cycle completion.
- `jethexa_description.urdf.xacro` sets diagonal inertias to 1.0 kg·m² even for the 0.02 kg coxa. Its implied radius of gyration is 7.07 m. Femur and tibia at 0.07 and 0.11 kg imply 3.78 m and 3.02 m. This is inconsistent with the scale of the local meshes and model. The mass distribution, axes, collision contact and simulation dynamics still need joint identification before selecting replacements. Matching stop limits by decreasing inertia alone would not establish fidelity.
- The installed leg model declares 6 N·m effort and 0.524 rad/s velocity. It uses effort-interface transmissions and PID settings of 1350/170, 1300/120 and 1250/66 for proportional/derivative terms by joint group. Controller enforcement and saturation need a measured torque/effort trace. The vendor ground sets 100/50 directional coefficients. Distal geometry declares 0.4/0.4 and its own stiffness/damping, so effective friction cannot be inferred from ground coefficients alone. The world specifies a 10 ms step and 100 Hz update target. No damping, friction, gain, collision geometry, or solver change was applied. The older contact capture observed contact-point motion, which supports slip as a hypothesis. It cannot separate slip from changes in the contact patch. [Previous contact study](evidence/phase-3-resumed/LOCOMOTION.md)

### Candidate decisions

A lower gait lift and slower walks were already tried without reliable improvement. Neither was repeated as a tuning campaign. The new matched diagnostic exercises the original 2.0 s native profile, the same native interface configured to the project's 0.8 s period, and the existing supervised form. The native cases use a separate loopback master, verify the graph has no motion services, and apply the vendor stop operation after a bounded pulse. The separate wall timeout terminates a stalled diagnostic. The fixture delays model spawn after the vendor world's saved clock epoch appears. It does not change the vendor model, controller, floor or gait defaults.

There is no retained locomotion correction. The placeholder inertia is an identified fidelity defect, but the current data do not isolate its effect from stance-target discontinuity and closed-loop/contact behavior. The smallest defensible next experiment would measure the stance target jump and resulting joint acceleration in one controlled fixture, then compare an explicitly rate-limited stance transition with unchanged initial model parameters. A simulation inertia correction needs engineering dimensions or mass properties and a fresh controller characterization, including torque and saturation. Pause and rollback tests should continue to use fault isolation and a guarded restart.

## Odometry and recovery

Phase 3 held-out replays are the strongest current comparison. Raw + gyro reduced median endpoint yaw error from 0.0176 to 0.0006 rad with unchanged 8.2 mm median translation error on five usable short starts. Scan + gyro reduced yaw to the same median but yielded 10.5 mm median translation error. Offline gains achieved 7.8 mm median translation and 0.0078 rad yaw. Stance legs gave 8.5 mm translation and 0.0193 rad yaw and still depend on support observability. The selected gyro, LiDAR and servo position readback have documented physical counterparts, but synchronized leg position data, contact telemetry and target-processor cost remain unverified. Keep separate estimate topics and use ground truth only for scoring. [Historical estimator data](evidence/phase-3-envelope/ODOMETRY.md) · [Hardware assessment](evidence/phase-3-resumed/HARDWARE_AND_ESTIMATOR.md)

The controller-loss and rollback cases have no demonstrated safe automatic recovery. In the preserved Phase 3 evidence an in-place clock rollback withheld fresh joint samples and an in-place controller restart failed to restore a confirmed posture. Keep the already tested guarded restart procedure. After restart, observe latched idle with a null source, require healthy standing feedback, reset explicitly, verify the source remains null, and separately authorize manual motion. Never launch an unlatched replacement to evade an active fault. [Guarded restart procedure](evidence/phase-3-envelope/RECOVERY.md)

## Reproduction

After rebuilding the isolated workspace, launch one fixture at a time. The legacy Gazebo build may require a pre-existing console log directory for the selected Gazebo port in a restricted VM. The values below were used in this investigation. If the preflight flags a busy port, let the active process exit or use another verified loopback pair.

```zsh
cd ~/jethexa_vm/phase-3r-motion-repair
source ~/jethexa_vm/phase-3r-ws/install/setup.zsh
phase3r_run=$(mktemp -d /tmp/phase3r-demo.XXXXXX)
TODDLER_SIM_ROS_PORT=17425 TODDLER_SIM_GAZEBO_PORT=17426 scripts/repair_baseline.zsh "$phase3r_run" native,native,forward,.7
python3 scripts/repair_trial_summary.py "$phase3r_run"
```

To review the previous stops without launching Gazebo, run the following.

```zsh
cd ~/jethexa_vm/phase-3r-motion-repair
phase3r_review=$(mktemp -d /tmp/phase3r-stop-review.XXXXXX)
python3 scripts/repair_stop_analysis.py "$phase3r_review" evidence/phase-3-resumed/entrance-baseline evidence/phase-3-resumed/baseline-retry-lateral-3
```

## Focused regression coverage

| Phase | Components and interfaces preserved | Changes or configuration updates | Regression performed | Remaining requalification |
|---|---|---|---|---|
| 1, 2, 2R | Vendor model, controller topology, scan, world files, TF, supervised interfaces | Separate catkin install overlay and diagnostic delayed spawn | Catkin build, original/simple/realistic launch resolution, flat and realistic Gazebo robot and controller feedback | Repeat motion at consistent host load and collect effort, target and contact synchronization |
| 4 | Gmapping, raw odometry, scan topic, map-to-odom authority and historical maps | Separate stationary runtime output directory | Stationary mapping captured 84 scans, published map, recorded TF authorities, saved two maps and reopened the final map at 0.05 m resolution | Repeat moving mapping if a motion or odometry correction is retained |
| 5 | AMCL, map_server, pose/particle interfaces, scan TF, map resolution/origins | A separate stationary runtime probe | Launch resolution and completed stationary AMCL retry on the saved Phase 4 map using raw odometry | Repeat moving localization after any qualified motion change. Existing long-route uncertainty remains |
| 6 | NavFn/DWA, costmaps, guard, swept footprint and isolated outputs | None | Launch resolution and strict-validator unit coverage. Virtual realistic-room batch completed. Forward goal succeeded, the invalid goal was rejected, and the lateral goal remained incomplete. Blocked route produced a surveyed near-clearance event at zero displacement | Recheck projected footprint, twists and clearance if gait dynamics or geometry changes |
| 7 | Target checks, movement lease, states and cancellation | None | Isolated HRI integration exercised target loss, resumption, localization/sensor faults, and hazard goal cancellation | Expanded goal failure and clearance cases remain out of scope for this repair checkpoint |
| 8 | eSpeak NG and Vosk, intent/caregiver interfaces and independent inhibition | None | Queue tests and integrated Vosk WAV plus synthetic HRI/guard/reference run with zero surveyed collision or near-clearance entries | Repeat with sustained original-platform load and authorized audible hardware when appropriate |

No operational interface update is required to use the diagnostic branch.
Its launch fixture and scripts are additional development entry points.
No comparison in this document permits autonomous JetHexa motion.

## Development outcomes and qualification decision

| Forward diagnostic | Duration | Physical stop | Stopping path | Wall stop |
|---|---:|---:|---:|---:|
| Native vendor period 2.0 s | 0.7 sim s | 3.77 sim s | 151.5 mm | 4.05 s |
| Adapted native period 0.8 s | 0.7 sim s | 2.00 sim s | 41.8 mm | 2.51 s |
| Project supervised period 0.8 s | 0.7 sim s | 1.96 sim s | 65.5 mm | 2.59 s |
| Realistic playroom supervised | 1.4 sim s | 1.86 sim s | 70.8 mm | 5.03 s |

Both native cases used the native stop and an initial stance request. Each row represents one usable development run. Even the best of the matched comparison missed both explicit limits. At the stop request, the native 2.0 s case had a net longitudinal displacement of −13.0 mm and lateral displacement of −6.7 mm in its initial heading frame. The adapted case had +14.5 mm and +2.5 mm. The native 2.0 s case eventually had +90.0 mm longitudinal travel including drain and settling. Endpoint displacement through the entire maneuver therefore obscures the initial direction error. A short-period setting improved this comparison yet cannot establish a reliable envelope. The measured RTF for matched supervised was 0.779. Another supervised flat run and the realistic run each had command-window RTF near 0.474. As runs were not load matched, these results cannot attribute a fixed delay to workload or supervision. [Attempts CSV](evidence/phase-3r/attempt-summary.csv) · [Measured stop plot](evidence/phase-3r/measured-stops.svg)

| Qualification gate | Result |
|---|---|
| Explicit stop ≤1.3 sim s and ≤30 mm | The principal fresh native, adapted and supervised checks all fail at least one limit, with both limits missed in each matched row. The earlier 25 usable starts remain 5/25 within both limits. |
| Watchdog expiry ≤1.8 sim s and ≤55 mm with healthy controllers | No new held-out publisher-loss campaign. Historical results and limits remain in force. A pause faults feedback and is a distinct test. |
| Physical hold with fault containment | A pause latched a feedback fault and reached stationarity. Controller loss latched and denied new authorization. The controller manager could restart the stopped controller, but it did not restore confirmed holding or permit reset. |
| Clock rollback | The completed retry latched in approximately 71 ms wall, received zero fresh new-epoch joint samples during the observation and rejected authorization and reset. One earlier capture was interrupted. |
| Guarded restart | The fresh launch blocked pre-reset authorization and commands, confirmed standing, accepted explicit reset while keeping the source disarmed, then executed a separately authorized command and confirmed a physical stop at 1.13 sim s and 29.1 mm. This is one independent recovery rehearsal. The historical repeat reliability remains 5/7. |
| Motion tracking and odometry | Directionality remains profile-dependent. The previous translation and trajectory failures remain unresolved. There was no candidate authority change or new held-out estimator qualification. |
| Independent stopping qualification | Five held-out starts per direction, heading/cancel variation, stale-command and publisher-loss matrices, and workload-matched long trials are incomplete. The current results fail the admission criterion for a claim of repaired operation. |

**Classification C.** Identified simulation fidelity and physical stopping limitations block qualification of the current candidate. Keep the diagnostic branch as an evidence and reproduction branch. Retain the original Phase 8 system as the recovery reference. Proceed with a model/actuator identification experiment before authorizing Phase 9 full system integration or any autonomous JetHexa movement. The next movement qualification must keep the existing stop gates, include repeat guarded recovery and hold-out odometry validation, and exercise representative compute load. Use existing isolated reference configurations for software-only demonstrations.
