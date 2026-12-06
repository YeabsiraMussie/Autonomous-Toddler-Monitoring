# Resumed Phase 3 qualification evidence

| Stage | Checkpoint |
| --- | --- |
| 3A Integration | Branch `phase-3-integration` retains the original branch refs. Supervisor diagnostics, realistic playroom assets and Phase 2R monitor are integrated. The package built and the realistic monitor's independent CSV verifier passed. The live scan/TF trace was captured with candidate instrumentation active. |
| 3B Controlled starts | Fresh supervised Gazebo launches in the realistic entrance fixture, with sample durations 0.7, 1.1, 1.4, 1.65 and 2.0 sim s. Heading and cancel phase vary across starts. The simple room contributes an exploratory comparison block. |
| 3C Physical intervention | The optional 30 mm swing lift replaces 40 mm only in explicit trials. The matched comparison and contact evidence did not support promoting it. |
| 3D Candidate | URDF stance kinematics and rate gyro are experimental. Raw and offline gains remain comparison baselines. Candidate yaw improved but translation missed the gate. |
| 3E Fault containment | All eight regression probes ran on the 30 mm comparison setup. Clock and controller recovery did not reach a verified healthy hold. |
| 3F Acceptance | The simulator is not ready for SLAM qualification. See the detailed stop, physical, and estimator evidence below. |

Evidence includes [physical locomotion](LOCOMOTION.md), [hardware and estimator](HARDWARE_AND_ESTIMATOR.md),
[motion safety](MOTION_SAFETY.md), [live scan and TF](tf-verified.txt), and
[individual metrics](analysis/metrics.json) with [group statistics](analysis/group-statistics.csv).
Each raw trial directory keeps its preflight, launch, client logs, manifest
and available compressed capture. The CSV export preserves model-frame
alignment, position errors, sample timing and stage labels. Its integrated
trajectory error is the trapezoidal integral of absolute planar position
error over matched samples, in m·s. Peak error, endpoint error and coverage
are separate measurements.

Early setup attempts include port unavailability and a standing timeout at
the requested realistic room centre. The entrance fixture was selected
for subsequent comparable trials. The initial simple and held-out batches
were interrupted after concurrent simulation load produced observation
and feedback timeouts. Captures and partial manifests from those batches
are retained. Retest directories are independent of the originals.
The original scan helper expected the simple room and therefore rejected
the realistic room. The timestamped realistic regression is reported in
the dedicated live trace.

The three personal forward runs remain in their original experiment
folders and in the previously verified local archive. They were used in
the prior analysis and never supplied candidate estimator inputs.
