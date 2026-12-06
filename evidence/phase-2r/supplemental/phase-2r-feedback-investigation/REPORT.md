# Phase 2R feedback-fault investigation

## Finding

An initial latch in the realistic-room run with Gazebo and RViz occurred
during idle at simulation time 35.55 s. The exact failed check was
Gazebo model-state freshness. The last accepted body update was **0.7538 s**
old against the **0.750 s** wall limit. Joint age was 0.7152 s, simulation
clock age was 0.7409 s, and the controller poll was 0.1171 s old. The
gait thread and all 18 command connections were healthy. The robot had
already met the standing criterion for 32.63 simulation seconds.

The longer outage affected all three Gazebo-fed streams. An independent
subscriber measured a 1.626 s body gap, 1.626 s clock gap and 1.619 s
joint gap in a follow-up. Gazebo's native transport showed a 1.805 s
world-stats gap in the same interval, with simulation time advancing
only 0.21 s between the two received samples and the pause flag remaining
false. A second native gap was 1.793 s. Four independent guest probes,
one pinned to each vCPU, ran over the follow-up and reported no scheduling
gap of 0.15 s or greater. This evidence places the interruption upstream
of the supervisor's ROS subscribers and argues against a whole-guest freeze.

A separate read-only clock probe recorded paired guest realtime steps of
+1.593 s and −1.586 s while monotonic clocks advanced normally in about
20 ms increments. The installed Gazebo 9 library's `GetWallTime()` calls
`clock_gettime(0, ...)`, which is Linux `CLOCK_REALTIME`. Gazebo's
step scheduler uses that clock to calculate when to sleep and when to
advance physics. A backward step after a forward step moves its next
wall-clock deadline ahead of the current clock reading. The supervisor
uses elapsed monotonic time for freshness, so its watchdog continues
counting while Gazebo waits. The responsible clock-setting process was
not traced. [Gazebo 9 world-step source](https://raw.githubusercontent.com/gazebosim/gazebo/gazebo9/gazebo/physics/World.cc)

A single-timeline headless confirmation recorded the following sequence
on the guest monotonic clock:

| Monotonic time (s) | Event |
| ---: | --- |
| 16150.013 | Guest realtime stepped forward 1.5902 s relative to monotonic |
| 16150.196 | Guest realtime stepped backward 1.5895 s relative to monotonic |
| 16150.935 | Supervisor latched while idle. Body age 0.7560 s, accepted joint age 0.7565 s and clock age 0.7536 s crossed the 0.750 s limit. Controller age remained 0.1998 s and all command connections were present. |
| 16151.786 | Independent ROS clock and body callbacks resumed after gaps of about 1.609 s. Joint feedback resumed after 1.600 s. |
| 16151.805 | Native Gazebo world statistics resumed after 1.800 s with its paused flag false. |

[Guest clocks](raw/clock-confirm.guest.jsonl) ·
[Supervisor](raw/clock-confirm-supervisor.log) ·
[Independent ROS arrivals](raw/clock-confirm.observer.jsonl) ·
[Native Gazebo stats](raw/clock-confirm.native.jsonl) ·
[Installed library and sync settings](raw/environment.txt)

The historical lapse has no saved per-gate trace. These findings describe
the reproduced failure and provide a mechanism consistent with the report.

## Current conditions and thresholds

`feedback_fault` can latch during `tick()` once the supervisor leaves
startup, even while idle and disarmed, if it is unhealthy and no latch
is present. It can also latch in `command()` after a command from the
selected source passes the no-latch and lease-expiry gates, if simulation
time has moved backward relative to the last tick or the health checks fail.
A backward clock observed in `tick()` directly uses the separate
`clock_reset` reason. The 0.5 s command watchdog uses the separate
`timeout` reason.

| Health input | Condition |
| --- | --- |
| Gait thread | Vendor control loop thread is alive |
| Controllers | A valid poll is less than 1.5 wall seconds old. Polling waits 0.25 s between calls. All 18 position controllers and the joint state controller must be running. A failed call or missing running controller clears freshness. |
| Joints | An accepted sample is less than 0.75 wall seconds old. Acceptance requires caller `/gazebo`, the expected joint-name set, 18 position and velocity values, all finite, and a simulation stamp age from 0 to 0.75 s inclusive. |
| Body | An accepted sample is less than 0.75 wall seconds old. ModelStates has no header stamp. It must come from `/gazebo`, contain JetHexa and have finite checked position, quaternion and velocity fields. |
| Command connections | Each of the 18 vendor joint command publishers has at least one subscriber |
| Simulation clock | ROS simulation time changed within the last 0.75 wall seconds |

Actual posture gates are separate. A joint speed or default pose error
of at least 0.10 rad/s or 0.10 rad updates the last unsettled time. For
body feedback the limits are 0.02 m/s planar speed, 0.10 rad/s angular
speed, and tilt above 0.10 rad. `standing_ready()` requires at least
0.5 simulation seconds since the most recent unsettled sample before
authorization or reset. It does not itself latch `feedback_fault`.
The standing stop state has a separate 4.0 simulation-second timeout.

The private parameters live at `/jethexa_controller`, including
`/jethexa_controller/feedback_timeout_wall`. A grep for only
`motion|supervisor` will miss them. The phase/latch is published on
`/motion/status`. The current code does not emit a per-gate fault
warning on `/rosout`. Reset success is a check at that instant. The
next time gap can relatch before authorization reaches the node.

## Six-condition comparison

The tests used the same origin spawn and supervisor, one session at a
time on loopback ports 17625 and 17626, with approximately 90 wall
seconds after standing. No movement authority was requested and no
latch was reset. Gaps are observed by the supervisor process. Controller
and standing checks were healthy when each first latch was recorded.

| World | Display | First failed gate(s) | Max joint accepted gap (s) | Max body gap (s) | Max clock gap (s) | Mean VM CPU busy |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| Realistic | Headless | Body | 1.622 | 1.632 | 1.632 | 10% |
| Realistic | Gazebo | Body, clock, joints | 1.596 | 1.598 | 1.604 | 60% |
| Realistic | Gazebo + RViz | Body | 1.573 | 1.608 | 1.609 | 85% |
| Basic | Headless | Clock | 1.590 | 1.576 | 1.610 | 11% |
| Basic | Gazebo | Body | 1.593 | 1.607 | 1.605 | 75% |
| Basic | Gazebo + RViz | Body, clock | 1.604 | 1.612 | 1.613 | 82% |

The six first latches aligned with one-minute boundaries on the guest
monotonic timeline within about 18 ms modulo 60 seconds. The controller
poll gaps were 0.277–0.346 s and all connections were present at the
latches. The greatest measured late joint stamp was 0.05 simulation
seconds. Future joint samples up to 0.04 s were rejected, consistent with
separately delivered clock and joint streams. Body raw and accepted gaps
were effectively the same. Maximum measured settled joint target error
was about 0.0052 rad and angular speed remained below 0.10 rad/s. GUI
load markedly increased CPU use, but eliminating both GUIs did not
eliminate the timed outage.

## Recommended next steps

1. With approval, use one steady time-sync authority for the Ubuntu guest.
   VMware Tools periodic synchronization and Ubuntu systemd-timesyncd were
   both enabled during the tests. VMware recommends native guest NTP with
   periodic VMware Tools synchronization disabled when using guest NTP.
   Confirm the guest can reach its configured time source first. Then
   retest disarmed for at least five periodic intervals, watching the
   realtime/monotonic offset and the **maximum** feedback ages under the
   intended GUI load. This would test the time-service hypothesis before
   qualifying manual motion again. [VMware Linux timekeeping guidance](https://knowledge.broadcom.com/external/article?legacyId=1006427)
2. Add structured, transition-only diagnostics in the Phase 3 supervisor
   after review. Preserve the existing boolean gates and latch priority.
   Record the failed checks, monotonic ages, thresholds, ROS stamp age and
   rejection counts, missing controller names, missing joint connections,
   and time since each posture gate last failed. Include the same details
   on authorization denial. The temporary probe already demonstrates the
   usefulness of this information.
3. If the required VM environment still steps realtime, evaluate a
   Gazebo maintenance fix that uses a monotonic clock for physics pacing
   and elapsed-world metrics while preserving wall-clock timestamps where
   an epoch is required. Keep the supervisor's monotonic safety gates.

The live implementation and both Git worktrees were left unchanged.
The diagnostic launcher generated temporary copies and did not issue
motion commands. CPU numbers are guest measurements. No Windows host
scheduler or clock-writer trace was available.
