# Integrated software prototype

## Development evidence across Phases 1–9A

| Phase | Function and evidence | Boundary |
|---|---|---|
| 1, 2, 2R | JetHexa Gazebo substrate, joint control, simple and realistic playrooms, LiDAR and TF, observed under Melodic/Gazebo 9. | Workspaces and manufacturer dependencies remain external to Git. |
| 3, 3R, 3R.2 | Supervised arbitration/watchdogs, guarded restart, physical Gazebo walking measurements, odometry experiments, and targeted fidelity tests. | Motion remains unqualified. Phase 3R found joints limiting the final settling interval. Phase 3R.2 inertia produced nonfinite feedback before commands, and the proposed blend refused the raised-foot gait boundary. Phase 9A is directly descended from Phase 8 and uses none of those experimental corrections. |
| 4 | Gmapping on supervised launches with isolated odometry comparisons, 0.05 m occupancy maps and map-server save/reopen. | Eight of twelve mapping attempts completed. The saved Phase 4 maps are inputs to Phase 9A. |
| 5 | AMCL stationary and supervised short-pulse localization, scan-time TF. | Ten stationary starts converged under the tested conditions. Wrong local priors required reseeding. Long routes remain unqualified. |
| 6 | NavFn, DWA, static and LiDAR costmaps, swept footprint, strict command validation, isolated reference navigation. | Geometry conflicts, below-plane hazards and longer detours remain open. |
| 7 | Synthetic target intake, acquisition dwell, observation-position planning, target-loss cancellation, goal-specific lease and virtual following. | Synthetic perception and idealized kinematics are the demonstrated configuration. |
| 8 | Offline recognition/synthesis, priority queue, caregiver records and independent hazard processing. | VM audio playback is clocked or routed to a null sink. Child speech recognition and delivery to a caregiver remain unverified. |
| 9A | Unified modes, validated synthetic perception adapter, caregiver snapshot, browser monitoring and measured integration. | No autonomous simulated gait, teammate CV implementation, physical verification, or Phase 9B bridge. |

Historical results and failure evidence remain in [the test report](TEST_RESULTS.md), [the technical report](TECHNICAL_REPORT.md), and their indexed evidence. The Phase 3R and 3R.2 worktrees are preserved on `phase-3r-motion-repair` and `phase-3r2-fidelity-repair`.

## Architecture and authority

```mermaid
flowchart LR
    Fixture[Synthetic proxy or CV test publisher] --> Adapter[CV ingress validator]
    Synthetic[Virtual demo target publisher] --> Target[/Phase 7 target/]
    Adapter --> Target
    Adapter --> Hazard[/Synthetic inhibition/]
    Adapter --> HRI[HRI decision and priority]
    Target --> Follow[Following and goal lease]
    Hazard --> Follow
    Hazard --> Guard[Independent navigation guard]
    Follow --> Nav[NavFn and DWA]
    Nav --> Guard
    Follow --> Guard
    Guard --> Ref[Isolated planar reference]
    Follow --> HRI
    Audio[Offline Vosk file input] --> HRI
    HRI --> TTS[eSpeak NG and playback]
    HRI --> Care[Caregiver event]
    Care --> Console[Local observer and snapshot]
    Care --> Record[Local recorder]
    Gazebo[Disarmed Gazebo visualization] --> AMCL[AMCL and saved map]
    Gazebo --> Supervisor[Existing health and standing supervisor]
```

The reference configuration owns the idealized pose and its TF, including the reference map/odom/base chain. The visualization configuration uses its own master, AMCL for map-to-odom, and the existing raw odometry and robot state context. Gmapping is a separate mapping mode in Phase 4 and does not simultaneously publish localization TF in Phase 9A. Navigation never publishes to a motion-supervisor ingress topic. The visualization profile clears the supervisor's enabled source set at startup. The supervisor still verifies standing, monitors freshness, and latches faults. Launch the modes on separate masters as documented.

| Mode | Map, navigation and pose source | Motion behavior |
|---|---|---|
| `virtual` | Saved map, ideal pose/synthetic scan, NavFn/DWA/guard | Only isolated reference commands integrate motion |
| `stationary` | Same reference stack, held pose | Following has observation-only behavior and no goal issuance |
| `cv` | Held reference with adapter as sole target publisher | Synthetic data validation and observation, no following goal |
| `visualization` | Gazebo LiDAR, AMCL, raw odometry, real simulated model | All three gait authorizations disabled |
| `hri` | No reference, planner, or Gazebo | Offline audio and event tests |

| Interfaces | Contract |
|---|---|
| `/scan`, `/phase6/obstacle_scan`, `/map`, `/amcl_pose`, `/phase6/reference/pose` | Timestamped scan/pose and saved map, with simulation and reference sources kept in separate modes. |
| `/move_base/goal`, `/move_base/cancel`, `/move_base/result`, `/move_base/make_plan` | Existing navigation action and planning service. |
| `/phase7/target`, `/phase7/target_lost`, `/phase7/status`, `/phase7/permit` | Existing target and following interfaces, with goal-specific permits. |
| `/phase6/diagnostic/cmd_vel`, `/phase6/reference/validated_cmd_vel`, `/phase6/validation/status` | Diagnostic planner command, guarded reference command and rejection status. |
| `/phase6/synthetic/hazard_inhibit` | Independent synthetic inhibition. CV mode asserts it on a validated hazard and clears it only on explicit synthetic reset. |
| `/phase9a/perception/{target,event,health,status}` | New ingress and validator telemetry. |
| `/hri/{audio_file,speech,intent,monitoring,request,playback,caregiver}` | Existing offline speech and caregiver event interfaces. |
| `/phase9a/caregiver`, `/phase9a/status` | Local receipt snapshot and observational integration health. |
| `/motion/{authorize_manual,authorize_navigation,authorize_following,cancel,estop,reset,status}` | Supervisor services/status remain available in visualization. Source authorizations are denied in Phase 9A. |

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Acquisition: fresh valid target
    Acquisition --> Observation: dwell and usable target
    Observation --> Planning: repositioning warranted
    Planning --> Following: feasible path and matching lease
    Following --> GoalComplete: successful result
    Following --> Lost: stale or invisible target; cancel and revoke
    Following --> Inhibited: hazard or localization/sensor failure
    Planning --> Inhibited: hazard invalidates pending goal
    Lost --> Acquisition: fresh valid observations
    Inhibited --> Acquisition: fault cleared and observations refilled
```

Observation-only modes stop at Observation. Navigation failures follow the existing retry anchor and timeout rules. HRI receives monitoring changes independently. It validates timestamps and confidence, publishes caregiver visibility, chooses a predefined message and priority, then queues playback. Higher priority can interrupt recreational speech. Stop and Be quiet affect conversation only. Local audio failures do not feed an enable signal to the guard.

## Teammate integration

In CV mode publish `toddler_sim/PerceptionHealth` to `/phase9a/perception/health` before `toddler_sim/TargetObservation` on `/phase9a/perception/target`. Use advancing observation stamps and one fixture producer. The adapter admits only the configured synthetic identity `synthetic-child`. It rejects a missing or older health stamp, unhealthy or stale health, stale target observations, confidence below 0.75, and unsupported metric frames or uncertainty. The existing follower independently rejects inconsistent jumps and stale inputs. An image-only ROI is accepted as a diagnostic and emits target loss for motion purposes. A calibrated metric observation must set `has_metric_position`, provide a same-stamp `PointStamped` in `map`, and report position sigma in metres. The current simulation gate is 0.12 m. Never derive distance from a bounding box alone. The adapter does not perform identity inference, pose estimation or frame registration for teammates.

Example for a synthetic pose/risky-action/hazard event, after sourcing the demo ROS environment. Pose event subtypes can name a teammate's reported pose classification; the current HRI treats a pose event as caregiver-only information.

```zsh
rostopic pub -1 /phase9a/perception/event toddler_sim/MonitoringEvent '{header: {stamp: now}, id: demo-risk-1, event_type: risky_action, hazard_type: synthetic_fixture, severity: 2, confidence: 0.98, synthetic: true}'
```

Generate health, ROI-only, metric, unhealthy and stale examples together using the documented `cv` trial. Real observations are intentionally held outside Phase 9A motion authority. Authentication, synchronization, calibrated transform resolution and source-specific perception acceptance remain teammate integration tasks.

The existing `CaregiverEvent` carries ID, event/acquisition time, severity, confidence, an interaction response key, playback outcome and an acknowledgement field. The new `CaregiverSnapshot` adds operating mode, target/hazard status, navigation status, integration readiness and lifecycle at local receipt. Event ID links later playback updates. The JSONL file proves local receipt by the console when present. The mock neither implements remote delivery nor changes acknowledgement. A caregiver application needs its own subscriber receipt, retries, deduplication and explicit acknowledgement.

## Phase 9B admission criteria

Retain all motion qualification limits and prove reliable forward, backward and turn stopping, guarded recovery, fault latching and separate reset/reauthorization under representative workload. Qualify the operational odom source independently, including translational drift and longer AMCL routes, and assess actual swept-footprint motion and below-plane hazards. Verify physical sensor availability, camera range/TF calibration, and Jetson resource margins. Characterize the real platform through a separately authorized protocol.

A future supervised bridge would need a qualified, timestamped `TwistStamped` request on the selected `/motion/navigation/cmd_vel` or `/motion/following/cmd_vel` ingress and the corresponding explicit authorization service. It must preserve the goal-specific lease and independent hazard/loss/watchdog behavior. No such bridge exists in Phase 9A. The isolated guard continues to publish only the reference command topic and the visualization supervisor denies all sources.

## Integrated evaluation

The [protocol](evidence/phase-9a/PROTOCOL.md) defined the provisional software checks before held-out capture. Each launch has its own master and evidence directory. Timing uses recorded ROS stamp deltas in wall-clock reference launches. The Gazebo pause uses a monotonic wall clock. Published command zeros and reference pose are software observations. Survey clearances apply to the idealized reference and omit unknown physical hazards. Some development runs overlapped on the VM, so their CPU differences are workload observations rather than controlled overhead estimates.

| Scenario | Demonstrated result |
|---|---|
| Normal monitoring | Stationary observation and target-acquired greeting. The observation-only soak issued zero goals and had zero reference displacement. |
| Reposition and finish | A validated following goal completed on the retry. The earlier completion harness tracked only the first goal ID and timed out after goal replacement. Its raw action log retained a later successful result. |
| Environmental hazard | Five measured interventions began with an active goal. Cancellation took 1.5–13.1 ms. All five had zero nonzero commands in the sampled window starting 650 ms after injection. |
| Risky action and pose events | Valid synthetic events reached the caregiver console. Risky action generated speech in the CV trace. Pose events were caregiver-only. |
| Loss and reacquisition | Virtual run observed target-lost in 444 ms, with goal cancellation in 51 ms. Reacquisition reached usable following/observation state in 535 ms. CV fixtures exercised missing target stream, stale stamps and explicit unhealthy reports. |
| Speech | The integrated run decoded synthetic Hello WAV. The HRI decision run exercised Stop, Be quiet, Repeat, stale and low-confidence rejection, and playback-aware gating. |
| Competing events | In the active virtual run recreational playback was interrupted in 11.9 ms; the hazard warning started in 109.7 ms. The guard processed inhibition independently. |
| Localization | Uncertain pose reached the invalid state in 44 ms. This intervention began without an active goal, so it provides no active-goal cancellation latency. |
| Audio and local consumer failures | Missing Vosk model, unavailable eSpeak executable, invalid ALSA device and killed local recorder were observed. Hazard still inhibited the virtual command stream, with structured caregiver publication/console receipt exercised. |
| Missing navigation process | Killing required move_base triggered launch shutdown, including the reference node. The initial fixture incorrectly waited for the external trial process to shut down. The retry checked disappearance of the reference node. |
| Scan loss | During an active goal, scan loss produced the unhealthy/observation state in 419 ms and goal cancellation in 420 ms. The goal-specific lease remained independent of audio. |
| Disarmed Gazebo and paused clock | All three authorization calls returned `source_disabled`. A paused-physics fixture observed the feedback latch in 1.10 wall seconds at the telemetry sampling cadence. Authorization remained denied after unpause. |

The measured virtual integration and completed goal had zero surveyed collision or near-clearance entries. Surveyed minimum clearance was 0.539 m in the integrated case; this includes the tested reference pose trace only. First caregiver publication took 1.0–1.9 ms in the four hazard runs that retained the original HRI recorder. The killed-recorder run retained a local receipt in the console, so the missing publication latency in that row remains missing in the timing CSV.

Vosk replay used the existing Phase 8 synthetic WAV fixtures. It recognized 21/24 commands, rejected 16/16 unrelated clips, and rejected 23/24 clips with embedded command words. The primary-set median decoder wall latency was 108 ms. The speech decision fixture generated clocked-file WAV starts with 69–238 ms synthesis. These values reflect the concurrent VM workload. No adult or child recordings, microphone recognition, acoustic echo or audible hardware playback were evaluated.

| VM workload | Median sampled CPU, percent of one core | Median summed process RSS |
|---|---:|---:|
| Active virtual trace | 37.0% | 594.8 MiB |
| 60-second stationary capture | 30.7% | 505.7 MiB |
| CV interface trace | 35.3% | 506.3 MiB |

The samples sum the reported processes and may double-count shared pages. The stationary window after the first five seconds ranged from 505.3 to 506.7 MiB. This is a short soak rather than an estimate of long-duration growth. In the active run the reference clock advanced 18.52 seconds in 18.47 wall seconds, as expected for the idealized model. A separate disarmed Gazebo run was used for standing and clock-fault evidence. No Jetson Nano workload measurements were made. The active integration trial samples of the original eight monitored nodes total about 38.4% of one core and 537 MiB, versus about 41.9% and 543 MiB in the Phase 8 Vosk integration reference. The process lists, concurrency and sampling windows differ. These values do not establish an integration speedup.

[Attempt inventory](evidence/phase-9a/attempts.csv) · [Individual fault timings](evidence/phase-9a/fault-timing.csv) · [Hazard graph](evidence/phase-9a/hazard-latency.svg) · [CPU graph](evidence/phase-9a/cpu_percent_one_core.svg) · [Memory graph](evidence/phase-9a/rss_mib.svg) · [Dashboard](evidence/phase-9a/stationary-retry/dashboard.png) · [Live RViz](evidence/phase-9a/virtual-b/live-following.png)

### Incomplete coverage

The first integration trial raced the playback gate. The initial stationary fixture mistook a test telemetry subscriber for a motion consumer, and the synthesis fault fixture initially published before the synthetic target subscriber connected. The interrupted recorder-fault launch retained its partial artifacts. The refined trials reran those conditions. The original dashboards caught before their asynchronous refresh are retained beside the live screenshot. The attempts table preserves incomplete runs and prior trial failures.

No broad held-out safety campaign, component auto-restart qualification, full clock rollback in the wall-clock reference, multi-producer perception conflict management, long-duration memory qualification, or full GUI camera validation was performed. The 60-second short soak, bounded hazard trials, and separate Gazebo proofs are software evidence. Phase 9A is suitable for teammate interface work within the isolated boundary. Phase 9B remains deferred.

### Minimal CV fixture fields

For an image-only sample, set a nonempty observation frame such as
`sim_camera`, `target_id: synthetic-child`, `visible: true`,
`synthetic: true`, `confidence: 0.98`, `has_image_roi: true`,
`image_roi.width: 96`, and `image_roi.height: 155`. Set
`has_metric_position: false`. For the metric variant set that flag true,
include `metric_position.header.frame_id: map` and the exact same
timestamp as the observation, and supply a calibrated point and valid
`position_sigma_m`. Test risk and hazard independently. A metric
observation and a pose event can share the same source observation time
while preserving distinct event IDs. For a full working stream, see
the executable CV fixture in [phase9a_trial.py](scripts/phase9a_trial.py).
