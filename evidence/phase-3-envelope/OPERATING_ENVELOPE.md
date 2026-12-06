# Stop envelope refinement

The original 40 mm lift, 0.8 s nominal gait cycle, 0.750 s feedback
freshness and 0.500 s watchdog were retained. Vendor gait and Gazebo
physics files were unchanged. These are bounded simulation development
trials through the existing supervisor.

## Why the baseline missed the stop gates

The prior realistic-playroom baseline had 25 usable starts and five
passes at 1.30 simulation seconds and 30 mm. Each of the five direction
profiles contributed one pass. The median time ranged from 1.46 sim s
for combined motion to 1.59 sim s for backward and lateral movement.
Leg speed was the last violated speed condition in all 25 captured
stops. The median time from request to the supervisor's standing-target
transition was 0.69 sim s. The median additional time to the recorder's
physical stop point was 1.05 sim s. Each is a separately computed
median. The software transition starts the hold command. Physical
stationarity still requires the actual measured joints to settle.

The phase proxy divides integrated raw motion by the constant commanded
velocity and by the vendor nominal 20 ms per generated point, then uses
the remainder of 40 ticks. It has capture and ROS timing uncertainty and
does not measure foot contact. Thirteen trials sampled in ticks 0–19 gave
zero passes and median stop time 1.81 sim s. Twelve in ticks 20–39 gave
five passes and median stop time 1.30 sim s. Heading, duration and phase
are confounded in the original matrix, so the binning does not prove a
causal effect of any one variable. Command real-time factor below 0.65
had 4/14 passes, versus 1/11 above or equal to 0.65. This does not support
a monotonic workload explanation. RTF reflects simulator progress per wall
time and is not a direct CPU utilization measurement.

The native generator keeps lifting feet at low commanded translation and
lets an active cycle drain before issuing the standing target. Reducing
speed can shorten travel while preserving lift, soft contact and joint
settling transients. The timing gate must be tested separately from path
distance and net progress.

## Screening and protocol

The initial screen fixed heading near 1.57 rad and command duration at
0.70 sim s. Independent launches tested 0.01, 0.02, 0.03 and 0.04 m/s
forward and 0.045, 0.09, 0.135 and 0.18 rad/s in rotation. The next
translation screen held speed fixed within each series and varied the
duration across 0.42, 0.79 and 1.50 sim s. A separate instrumented pair
recorded contact geometry. Rotation repeats included a changed heading.

No forward trial in the first screen met both limits. The 0.01 m/s trial
settled after 1.92 sim s and 27.2 mm, with −1.2 mm net forward progress.
The 0.03 m/s run settled faster at 1.63 sim s and travelled 42.7 mm. At
0.02 m/s, varying duration changed the result from 1.82 s / 37.9 mm to
1.20 s / 24.5 mm to 2.28 s / 50.9 mm. A duration near a nominal cycle
was useful in that run. Duration and phase are different because gait
application starts after command receipt and the phase clock depends on
the actual generator steps.

The 0.045 rad/s repeat satisfied stop limits but net yaw was only
0.0046 rad. The 0.09 rad/s runs at the original heading achieved 1.27
and 1.26 sim s with net yaw around 0.022 rad. Changing the heading to
2.07 rad increased stopping time to 1.87 sim s in one run under higher
observed load. One trial at 0.18 rad/s also met both stop limits. The
speed screen does not support a blanket lower-is-safer conclusion.

The next diagnostic repeats use a target of 32 applied vendor ticks.
The trial harness stops the bounded pulse at the target, or at the
hard simulation/wall bound if the tick target has not been reached.
It uses raw pose only to observe integrated gait ticks. Real operator
cancel, watchdog and e-stop still go directly to normal supervisor
handling. The pulse experiment never waits to act on a safety request.
The held-out starts change heading and test forward, backward, lateral,
rotation and combined motion independently. For this engineering screen,
use at least 5 mm projected translation or 0.02 rad requested yaw as a
minimal movement check, in addition to the original stop criteria. These
small distances establish motion observability, not application adequacy.

The contact pair used 0.02 and 0.03 m/s at 0.79 sim s. Rigid contact-point
velocity estimates were about 0.0170 m/s median during command in both
runs, versus about 0.000013 m/s before motion. These are estimates from
stamped simulated collision points and nearby headerless link poses,
and are sensitive to contact-patch switching and sampling offsets.
The two instrumented trials had different stop outcomes despite similar
median contact-point motion. The measurements do not isolate friction
or slip as the sole limiting factor.

## Repetition and held-out result

The 0.02 m/s forward pulse was selected before held-out testing. Both
repeats reached 32–33 ticks, confirmed physical stops in 1.01 and
1.06 sim s over 15.5 and 19.7 mm, and advanced 15.6–16.4 mm. At
0.03 m/s one of two repeats met both limits. At 0.09 rad/s the completed
32-tick rotation repeat took 1.32 sim s. The other rotation repeat
could not establish the startup hold. The frozen translational speed,
angular speed and pulse target are in [selection.json](frozen-selection.json).

| Held-out profile | Physical stop (sim s / mm) | Outcome |
| --- | ---: | --- |
| Forward A | 1.23 / 23.0 | Both stop limits met, with 10.5 mm forward progress |
| Forward B | — | Startup standing unconfirmed, no lease granted |
| Backward | — | Startup standing unconfirmed, no lease granted |
| Lateral | 1.48 / 19.4 | Stop time missed |
| Rotation A | 1.17 / 19.2 | Stop limits met, net yaw 0.0156 rad below the 0.020 rad movement check |
| Rotation B | 1.37 / 13.9 | Stop time missed |
| Combined | 1.24 / 21.2 | Both stop limits and movement checks met |

The original held-out set produced five applied motions in seven attempts.
Three met both physical stop targets and two met the stop and movement
checks together. All five applied motions eventually confirmed physical
stationarity. The two unavailable starts stayed in the standing phase and
latched a stop timeout. Their diagnostics indicated an out-of-target right
front tibia despite low measured joint speed. This is direct evidence of
a standing-confirmation failure. It does not establish why that joint
missed its target. The backward reference-heading run used the same
frozen pulse parameters for estimator comparison and is reported
separately. It does not replace the failed independent start.

A 0.02 m/s command would take 50 seconds per metre even with
ideal continuous progress. The successful gated forward pulses advanced
roughly 10–16 mm and required a separate stop and hold, so the resulting
point-to-point pace would be slower. This materially limits mobile
following and rapid repositioning. Short supervised repositioning
remains suitable for simulator development. Stationary monitoring and
interaction can be demonstrated independently of the motion gate.
