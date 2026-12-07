# Changelog

## Phase 2R timekeeping and diagnostics

- Retained Ubuntu time synchronization and disabled VMware Tools periodic sync.
- Added transition-only supervisor fault details and specific authorization-denial reasons.
- Recorded the disarmed timekeeping comparison and supervised follow-up.

## Phase 2R Gazebo integration

- Exported the approved native home and converted the visual geometry and oak
  texture to an indexed local COLLADA asset.
- Added a separate realistic world, static collision proxies, supervised
  launch and six independently configurable simulation props.
- Added Gazebo and RViz captures, environment verification and comparative
  benchmark evidence to the Phase 2R report.

## Phase 2R design review

- Created the editable 5 × 4 m Sweet Home 3D playroom, dimensioned floor plan
  and two interior renders with embedded local assets.
- Recorded furniture dimensions and attribution, VM compatibility, and a
  preliminary JetHexa foot sweep from the installed kinematics library.
- Reached the design review gate before the Gazebo export and runtime stages.

## Phase 3 development

- Default project bring-up uses an exclusive stamped-command lease and a
  simulated motion supervisor with native gait drain, standing hold,
  dual-clock expiration, and explicit emergency-stop reset and reauthorization.
- Added repeated stopping and fault probes, raw capture, independent
  odometry validation and an offline calibration comparison.
- Retained the Phase 1–2 bring-up and diagnostic procedure behind
  `legacy_gait:=true`.

## 0.1.0

- Added the project-owned baseline and playroom launches.
- Added a primitive playroom, ray LiDAR Xacro and RViz configuration.
- Reused the manufacturer odometry TF relay and added Gazebo reference odometry.
- Added Zsh setup, port preflight, bounded motion trials and a timestamped scan check.
- Recorded offline verification and the local socket restriction blocking runtime acceptance.

### Runtime validation follow-up

- Recorded the process inventory, loopback preflight failure and rejected scoped
  launch request.
- Added the per-requirement runtime acceptance checklist. Simulation code was
  unchanged.

### Phase 1 and 2 runtime validation

- Added loopback port overrides for sessions with occupied default ports.
- Repaired the simulation gait wrapper's PID lookup and added runtime checks
  for changing joint targets and pre-command drift.
- Recorded Gazebo motion, stopping, odometry, LiDAR and TF measurements from
  fresh baseline and furnished playroom launches.

## Resumed Phase 3

- Integrated Phase 2R supervisor diagnostics and realistic-playroom tools on the Phase 3 integration branch.
- Added instrumented gait, contact, joint tracking and fault qualification captures.
- Added an opt-in stance-leg and gyro odometry candidate with its own output and quality topics.
- Added comparative CSV and SVG exports, preserving the recorded Phase 2R and original Phase 3 results.

## Phase 3 envelope refinement

- Screened velocity and cancellation phase within the existing supervisor limits.
- Added bounded gait-tick probes, an explicit recovery-latched simulator start, and replayable LiDAR and gyro evidence.
- Evaluated local scan registration, gyro assistance and a stance cross-check without changing production odometry or TF authority.

## Phase 4 SLAM

- Added supervised Gmapping launches, isolated odometry comparisons and RViz layouts.
- Added saved-map review, bounded mapping trials, geometry scoring and trajectory capture.
- Recorded simple and realistic playroom maps, live screenshots, aborts and runtime results.

## Phase 5

- Add isolated ROS Melodic AMCL bring-up, saved-map loading and a
  localization RViz profile for both playrooms.
- Add stationary, robustness and bounded supervised trial tooling with
  timestamp-aligned evaluation against independently registered truth.
- Preserve raw odometry as the default and retain the Phase 3 motion
  qualification limits and Phase 4 mapping evidence.

## Phase 6

- Add Melodic NavFn, DWA and costmap integration with diagnostic-only
  velocity output and a separate-master kinematic reference.
- Audit a leg-aware footprint and preserve unknown occupancy in both
  diagnostic costmaps.
- Record static planning, stationary obstacle response, timing, isolation
  and reference experiments. Actual JetHexa navigation remains deferred.

### Phase 6 refinement

- Validate diagnostic commands against a swept footprint, map, scan,
  localization and goal state while retaining raw DWA output for audit.
- Add isolated reference tests for command rejection and synthetic hazard
  inhibition and document the proposed Phase 7 interfaces.

## Phase 7

- Add labelled target messages, the isolated following state machine,
  observation pose planning and goal-specific short leases.
- Retain the Phase 6 command guard and add a live target keep-out check
  for following paths and output.
- Record held and moving reference evidence and document the synthetic
  demonstration and perception-adapter contracts.

## Phase 8 human–robot interaction

Phase 8 adds offline speech commands and WAV synthesis, prioritized responses, and structured caregiver events. Tests used synthetic speech and isolated reference navigation, with a separate stationary Gazebo check. Phase 3 motion qualification remains incomplete.

[HRI design](PHASE8_HRI.md) · [Personal demonstration](PHASE8_DEMO.md) · [Measured results and evidence](evidence/phase-8/RESULTS.md)
