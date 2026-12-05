# Phase 2R timekeeping correction and supervisor diagnostics

## Configuration and rollback

VMware Tools periodic synchronization was enabled before this change.
Ubuntu `systemd-timesyncd` was also enabled, active and synchronized to
`ntp.ubuntu.com` at `91.189.91.157:123`. A direct read-only NTP probe
received valid stratum-2 replies from the configured address and another
resolved Ubuntu pool address. The probe did not set the system clock.

The only timekeeping change was the guest command below. It succeeded
from the current user account without sudo.

```bash
vmware-toolbox-cmd timesync disable
vmware-toolbox-cmd timesync status
timedatectl status
```

VMware periodic sync reported `Disabled`. Ubuntu time sync remained
active and synchronized. No `ntpd` or `chronyd` service was running.
VMware lifecycle sync options, OS packages, and ROS and Gazebo versions
were left as supplied.

To roll back the periodic VMware flag, stop the demonstration first
and run:

```bash
vmware-toolbox-cmd timesync enable
vmware-toolbox-cmd timesync status
timedatectl status
```

This restores the preceding two-authority configuration and can
reintroduce the observed discontinuity. Use the same VM account
for which the command was verified.

[Before](time-before.txt) · [After](time-after.txt) · [NTP probe](ntp-reachability.txt) ·
[VMware Linux timekeeping guidance](https://knowledge.broadcom.com/external/article?legacyId=1006427)

## Method

The prior [comparison](before-comparison.csv) used approximately 90 seconds
per disarmed run. It reproduced a fault in each configuration and found
approximately 1.6-second maximum feedback gaps and paired guest-realtime
steps. The post-change disarmed windows run on an isolated loopback graph,
against the same supervisor revision and diagnostic copy used for that
investigation so the freshness measurements remain comparable. The
production supervisor with its new diagnostic payload is exercised in
the subsequent live diagnostic and supervised tests.

All playroom tests use the same origin spawn and simulated controllers.
Measurement starts after idle standing. The GUI and RViz configurations
use the normal launch paths and the VM desktop. A separate process records
guest realtime against monotonic time with a 25 ms step detection threshold.
Another subscriber records Gazebo-fed topic arrival times, guest CPU
counters and individual process CPU counters. The supervisor-side trace
records monotonic ages and the gaps between accepted messages. Real-time
factor is the ratio of the elapsed ROS simulation clock to elapsed monotonic
wall time between the first and last samples within the measured window.

The movement gate requires the four 300-second disarmed windows and the
900-second Gazebo-plus-RViz window to complete, with the expected client
processes, correct thresholds, advancing simulation time, and evidence
of no unexpected latch, motion authority, timestamp step or health-age
limit violation. CPU percentages for a single process use one logical CPU
as 100%. Guest percentages are across all four logical CPUs.

## Disarmed results

All five measured windows passed. No realtime step above the 25 ms
detection threshold or unexpected latch was recorded. The test windows
covered 2125.3 seconds in aggregate. In the prior comparison all four
matching configurations had first latches and maximum gaps above
1.6 seconds. The following per-stream figures after the change are
arrival gaps, with controller gaps measured between good controller polls.

| Configuration | Wall s | Before max feedback gap s | Joint s | Body s | Clock s | Controller s | RTF | Guest CPU |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Basic, headless | 305.0 | 1.610 | 0.143 | 0.131 | 0.126 | 0.325 | 0.993 | 19.9% |
| Realistic, headless | 305.1 | 1.632 | 0.168 | 0.051 | 0.086 | 0.290 | 0.998 | 15.1% |
| Realistic, Gazebo | 305.0 | 1.604 | 0.149 | 0.113 | 0.116 | 0.313 | 0.978 | 62.0% |
| Realistic, Gazebo and RViz | 305.1 | 1.609 | 0.154 | 0.131 | 0.135 | 0.370 | 0.913 | 78.1% |
| Realistic, Gazebo and RViz (long) | 905.1 | — | 0.156 | 0.069 | 0.070 | 0.321 | 0.920 | 79.2% |

The greatest controller freshness age was 0.353 seconds against
the unchanged 1.5-second controller gate. The greatest joint, body and
clock freshness ages at the supervisor tick were 0.162, 0.130 and
0.115 seconds respectively against the unchanged 0.750-second gate.
Ubuntu time synchronization was still active after the full disarmed
matrix. [Post-matrix time settings](time-after-stability.txt)

[Stability CSV](stability.csv) · [Before and after feedback gaps](figures/feedback-gaps.svg) · [CPU and real-time factor](figures/runtime-load.svg) · [Raw runs](raw/)

## Supervisor diagnostic behavior

The source-only change is based on the shared Phase 3 supervisor at
`e114388`. Its tests compare the health, standing and authorization
decisions with the pre-change Phase 2R baseline at `c012a42`. The Phase 3
worktree was left untouched. The source-only commit `439ca84` can be reviewed or
cherry-picked independently of the experiment evidence.

- The original health predicate order remains intact, with names attached
  to its checks. A feedback or clock-reset transition captures the first
  failed check and a snapshot of all observable checks, monotonic ages,
  applicable thresholds, controller poll details and command connections.
- `fault_detail` stays attached to the latched `/motion/status` state across
  stop transitions. Normal state deduplication remains in place. Timestamp
  rejections are held as last observations and appear on the next relevant
  transition or denial together with cumulative timestamp-rejection counts.
- A rejected authorization returns a JSON explanation in the existing
  Trigger response. The request stays unsuccessful under the same
  source, phase, latch, health and standing conditions.
- The standing section reports the 0.5 s required simulated hold, time
  since each posture violation, offending joint targets, and body
  velocity and tilt limits. Command expiry still uses the 0.5 s watchdog.
  Gazebo feedback remains subject to the 0.750 s wall limit.

[Source](../../scripts/motion_supervisor.py) · [Boundary checks](diagnostic-checks.txt)

## Live transition diagnostics

The production node denied the navigation source with `source_disabled`.
A deliberate disarmed Gazebo pause made body freshness cross the gate at
0.751 s, while accepted joints were 0.723 s old, the simulation clock
0.743 s old, and the controller poll 0.201 s old. The fault transition
identified `body_feedback` as the failed check. A subsequent manual
authorization request returned `latch_feedback_fault` and the original
snapshot. The harness unpaused and closed that trial without clearing
the latch or moving the robot. [Live diagnostic trace](raw/movement/diagnostics/result.json)

## Supervised movement after the gate

The separate production overlay built successfully. All seven bounded
1.4 simulation-second trials authorized manual motion, showed Gazebo
body movement in the requested direction, and confirmed sustained
stationarity after the tested stop. The GUI trial ran with both Gazebo
and RViz open. These are short movement checks, and the displacements
describe the simulator rather than motion accuracy on a physical robot.

| Trial | Stop response | Maximum motion in commanded direction | Simulated stop time | Confirmed stationary observation |
| --- | --- | ---: | ---: | ---: |
| Forward | cancel | 13.8 mm | 0.840 s | 2.84 s |
| Backward | cancel | 12.8 mm | 0.760 s | 2.91 s |
| Sideways | cancel | 33.4 mm | 0.850 s | 2.84 s |
| Turn | cancel | 0.024 rad | 0.780 s | 2.92 s |
| Emergency stop | estop | 17.3 mm | 0.830 s | 2.84 s |
| Publisher loss | timeout | 14.9 mm | 1.660 s | 2.79 s |
| Forward with Gazebo and RViz | cancel | 16.5 mm | 0.910 s | 2.78 s |


The publisher-loss run entered the timeout response 0.507 wall seconds
after the last observed command. The emergency-stop run rejected
authorization and commands while latched. After a healthy standing hold,
an explicit reset cleared the latch and motion still required separate
authorization. The normal cancellation cases returned to the standing
hold. No thresholds were changed.

[Motion CSV](movement.csv) · [Raw motion events](raw/movement/) ·
[Suite log](raw/movement/sequence.log) · [Catkin build](raw/movement/catkin.log)

## Demo startup

The [README](../../README.md#phase-2r-realistic-playroom) gives the standalone
`/tmp/jethexa-phase2r-demo` overlay build and exact loopback environment.
A shell inside `~/jethexa_vm` would discover the parent catkin workspace
if a nested uninitialized overlay were used. Keep the demo overlay in
`/tmp` as shown. The standard launch command, after sourcing that setup, is:

```zsh
python3 ~/jethexa_vm/phase-2r/scripts/check_ports.py &&
  roslaunch toddler_sim realistic_playroom.launch variant:=standard gui:=true rviz:=true \
  spawn_x:=0 spawn_y:=0 spawn_yaw:=0
```

JetHexa starts disarmed. Use `rostopic echo -n 1 /motion/status` to check
for idle with a null latch. Cancel any active manual lease and confirm
idle before stopping roslaunch with Ctrl+C.

## Evidence layout

For each disarmed scenario, the raw archive contains the supervisor
launch trace, the external timing and CPU samples, guest-clock samples,
and the monotonic start and end markers. The marker at the end precedes
the intentional shutdown. Controller and transport faults logged while
the harness unloads controllers after that marker are expected teardown
events. They do not enter the disarmed staging gate.

The production live-diagnostic check is separate and intentionally pauses
the disarmed simulator to verify the fault details and lease denial.
It cannot grant motion because it requests a disabled source in the
healthy case and requests manual authority only after confirming a latch.

The [plot generator](plot_stability.py) renders the graphs from the CSV
measurements. The [stability summarizer](summarize_stability.py) also
enforces the movement gate. The [supervised runner](run_supervised_validation.bash)
builds a separate production overlay after the disarmed data passes.
