# Phase 9A.1 integration readiness and team handover

The working branch is `phase-9a1-integration-readiness`, based on
Phase 9A commit `5e1e4ef8fd2c81d875f7b4b69cc931f544ac89c5`. The original
Phase 9A and all earlier diagnostic branches remain available. Existing
message definitions and operational nodes are unchanged. The only added
wire type is a synthetic mock receipt, separate from the caregiver event
and safety channels.

## Handover sections

1. [Child tracking, pose estimation and risky actions](docs/phase-9a1/TRACKING_AND_POSE.md)
2. [Environmental hazards and caregiver application](docs/phase-9a1/HAZARDS_AND_CAREGIVER.md)
3. [ROS navigation, following and HRI](docs/phase-9a1/ROS_HANDOVER.md)

[Jetson Nano deployment readiness](docs/phase-9a1/DEPLOYMENT.md) ·
[Manifest](docs/phase-9a1/deployment-manifest.yaml) ·
[Branch history](https://github.com/YeabsiraMussie/Autonomous-Toddler-Monitoring/commits/phase-9a1-integration-readiness)

## Interface verdict

The adapter and mock consumer are ready for teammate contract tests in
the isolated graph. The synthetic CV route requires test provenance and
rejects real observations for control. Teammates can publish shadow
samples, compare them against the contract and run the fixture without
connecting any physical gait or authorization input. A versioned
handover decision is still needed for image dimensions/crop lineage,
hazard geometry, action duration and target ID metadata outside the
current compact ROS messages.

The tracker and pose/action teammates own identity continuity,
confidence semantics, acquisition and source metadata, range calibration
and the proposed action vocabulary. The hazard teammate owns event
taxonomy, observed range uncertainty and inhibition lifecycle across
multiple sources. The caregiver teammate owns application receipt,
delivery retries, deduplication, privacy and authenticated user
acknowledgement. ROS, navigation, following and HRI retain their existing
roles and the gated dataflow in Part 3.

Physical access is required to check the actual camera/LiDAR variant and
calibration, ALSA input and output, Jetson throughput and power/thermal
headroom, physical contact/actuator dynamics and motion/odometry
qualification under a separately approved protocol. Software that has
passed these fixture tests has no authority to enable JetHexa motion.
Phase 3 remains unqualified and Phase 9B remains deferred.

## What the test runner proves

The synthetic CV suite runs on its own master with held reference pose
and observation-only following. It covers a valid target and health,
missing source frame, NaN, wrong planner frame, unresolved camera frame,
stale and future stamps, low confidence, invalid and changed identities,
same-stamp conflict, visibility loss, image-only detection, absent
metric/ROI, high uncertainty, health loss and fresh recovery. Each
rejection is checked against the target forwarding stream. Across that
suite no goals or nonzero commands are allowed. The final caregiver
check correlates report, console receipt and explicitly synthetic mock
receipt. It leaves the existing human acknowledgement field false.

The unresolved camera fixture checks rejection of a point in a frame
that has no transform to map. It does not exercise a TF lookup
algorithm because resolving camera TF is a producer-side requirement
in the current design. Pixel-tolerance validation and quality against
actual frames remain teammate tests.

[Contract results](evidence/phase-9a1/contract-01/contract.json) ·
[Mock receipt log](evidence/phase-9a1/contract-01/mock-receipts.jsonl) ·
[Automated tests](docs/phase-9a1/ROS_HANDOVER.md#automated-interface-use)

## Measurement method

The continuous run uses the virtual realistic-room configuration with
the existing Phase 9A production node code and Phase 9A.1 streaming
observer. The reference clock follows ROS wall time on this fixture,
unlike Gazebo `/clock`; its clock ratio cannot establish Gazebo
physics real-time performance. Each 75-second cycle schedules target
acquisition, a target move, hazard assertion, loss, restoration, a local
synthetic Hello WAV and a risky-action report. Goals come from following
and the guard handles cancellation. The observer samples both clocks,
message counts, readiness, isolation, recent commands, event times and
speech outcomes without storing every drive sample in memory.

The console samples individual process CPU and RSS. Sum CPU as percent
of one core. Summed RSS may double-count shared pages. A playback
request seen queued and subsequently started/terminated is an observed
queue record rather than direct access to internal queue memory. The
dashboard timeline is separately capped. The console is telemetry. A
degraded or absent dashboard does not directly assert or clear the
navigation guard. Concurrency includes short regression/fault probes
on separate masters on the same VM, so CPU peaks are system observations
rather than controlled isolated-load capacity measurements.

The first soak launch retained an invalid startup attempt. It omitted
the reference-port environment variables and exited before sustained
measurements. The corrected runner used a fresh output directory and
the existing isolated port pair. Complete attempt outcomes are retained
with their own client and launch captures.

## Regression coverage

| Phase | Current check and scope |
|---|---|
| 4 | Stationary Gmapping on the simple room, saved map and scan capture. Phase 4 map contents and production launch are unchanged. |
| 5 | Stationary AMCL using the saved map, with captured scans and raw odometry. No corrected motion or new odometry authority. |
| 6 | Seven navigation guard cases and runtime virtual guard/goal traces. This includes strict limits, freshness, route sweep and invalid pose handling. |
| 7 | Synthetic following, independent hazard and loss/cancel tests, planner and required perception death, and repeated workload cycles. |
| 8 | Three HRI queue tests, the unchanged TTS/ASR fault paths, and WAV synthesis/recognition throughout the virtual run. |
| 9A | Launch resolution, reference integration, disarmed topology, CV contract and local caregiver receipt. |

The test message addition does not change existing ROS message MD5
definitions or public topics. Existing launch files and operational
node source are unchanged from Phase 9A. Passing those regression
checks preserves the current software behavior; no new hardware
performance or motion qualification follows.

[Failure and restart matrix](docs/phase-9a1/RECOVERY_MATRIX.md) ·
[Build record](evidence/phase-9a1/build.txt) ·
[Launch resolution](evidence/phase-9a1/launch-tests.txt) ·
[Full attempt inventory](evidence/phase-9a1/attempts.csv)

## Sustained stability and computational performance

The continuous retry completed **1,800.025 wall seconds** and **1,800.025
reference-clock seconds** in the realistic-room virtual graph. The
clock ratio was 1.0000. Every sampled readiness snapshot reported ready
and isolated. The console rate averaged 0.89 Hz and some one-second
sample bins held the same most recent snapshot. No required node exit
was observed during the run. Temporary navigation health and following
failure states are retained in the event log rather than hidden by the
overall readiness indicator.

| Measure | Observed result |
|---|---|
| Hazard inhibition | 24/24 sampled windows suppressed nonzero reference commands between 0.65 and 1.5 s. Four hazards began with an active goal, and all four matching goals cancelled. |
| Hazard state and cancellation | Median/P95 hazard-to-inhibition state 28.6/50.1 ms. Active goal cancellation median 4.8 ms and worst 5.9 ms across four cases. |
| Following availability | Three transitions to goal completion. Some later reposition opportunities were rejected near a failed target anchor, and brief invalid-localization or scan/costmap states occurred. Thus ongoing software operation did not imply continuous goal availability. |
| Audio and queue | 24 Vosk decode outcomes, 96 queued/started/completed playback requests, and no pending observed request at finish. Peak observed waiting count 1; dashboard history stayed within 25 records. Decode median/P95 80/383 ms, first warm-up outlier 3.56 s. Synthesis median/P95 76/229 ms. |
| Caregiver processing | 370 local snapshot messages including lifecycle updates. First receipt from event stamp median/P95 3.46/13.63 ms for pending/caregiver-only records. |
| Message rates | Following 18.92 Hz, guard 19.76 Hz, reference commands 19.69 Hz, synthetic scan 9.20 Hz, target 9.86 Hz. |
| CPU | Summed median 41.6%, P95 55.0% and peak 143.6% of one core, across sampled nodes. |
| Memory | Summed median 643.6 MiB and peak 646.8 MiB. Vosk lazy loading accounted for about 132 MiB of per-node growth. After the 120 s warm-up cut, summed RSS increased 6.38 MiB from first to last sample. The console process rose from 46.7 to 52.6 MiB over the full sampled period. |
| Compatibility reference | Prior Phase 9A short virtual run reported 37.0% median sampled CPU and 594.8 MiB median summed RSS. Different active/idle mixes and warm-up windows prevent attributing the difference to Phase 9A.1 changes. |

Warm steady-state page growth and longer-run accumulation remain open.
The trial shows a 30-minute observation window, not a soak beyond that
duration. The physical JetHexa and actual Jetson Nano were outside the
test graph. The archive counts failed runs, setup interruptions, and
uncaptured exits separately. The mapping and AMCL retries recorded 89
and 127 scans. All 21 final CV/caregiver checks passed, including
duplicate/conflict behavior and a correlated single mock receipt. The
readiness suite supports isolated teammate contract work, with live
input adaptation and hardware validation still to be done.

[Machine-readable summary](evidence/phase-9a1/soak-summary.json) ·
[Per-node resources](evidence/phase-9a1/per-node.csv) ·
[CPU trace](evidence/phase-9a1/soak-cpu.svg) ·
[RSS trace](evidence/phase-9a1/soak-rss.svg) ·
[Hazard timing](evidence/phase-9a1/inhibition-timing.svg) ·
[Final contract cases](evidence/phase-9a1/contract-final/contract.json)
