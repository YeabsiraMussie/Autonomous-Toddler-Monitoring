# Phase 6 focused refinement

The implementation extends commit `678d100` on `phase-6-navigation`.
The [registered gates](PROTOCOL.md) hold the existing controller ceiling,
occupancy policy and room data fixed. The original evidence remains in
[evidence/phase-6](../phase-6/RESULTS.md).

## Archived path failures and availability

The original main stationary cases returned 49 static routes. Applying
the independent saved-raster guard to their exact stored path points
retained 48 and rejected one. Across the larger archive, 63 of 64
returned routes passed this raster-only test. The rejected
`realistic-crawl-verified/near-obstacle` route ended in a cell reported
with inflated cost 99. The independent sweep crossed non-free raster
space and had a **−0.110 m** conservative raster clearance bound.
The same route had **−0.100 m** surveyed clearance against the sofa seat.
A centerline test alone missed the footprint intersection. The provider
is NavFn's discretized costmap path and appended goal, with an asynchronous
costmap snapshot from the recorder. The data do not establish exactly
which costmap sample NavFn saw when it accepted the endpoint.

The three other Phase 6 surveyed overlaps were repeat returns of the
same realistic `southeast` route near the simulated ball. Their saved
raster bound was **+0.059 m**, while the surveyed bound was **−0.038 m**.
Translation perturbations of ±20 mm or yaw perturbations of ±0.02 rad in the
evaluation registration left the ball result negative, approximately
−0.053 to −0.022 m. This focused sensitivity check is not an estimate of
full map-registration uncertainty. The positive raster result alongside
negative geometry supports incomplete obstacle representation as the
main explanation. The sphere's conservative survey bound is independent
of the planner. A missing object remains missing under any inflation
setting.

The footprint is still the padded envelope measured in Phase 6. The
check uses its 0.295 m circumscribed disk for arbitrary orientations,
samples route translation at no more than 12.5 mm and subtracts half
the interval and the cell circumradius. The latter allowance covers the
whole cell square. In-place rotation uses the same containing disk.
Saved occupied and unknown cells and the map exterior are blocked.
The live global costmap adds marked lethal and unknown cells without
treating its soft inflation as new geometry. A separate short sweep
checks the current pose and candidate Twist. This conservatism may
reject marginal routes. Read the [raw audit](archived-route-audit.csv)
and [measured clearance graph](archived-clearance.svg).

## Direction and strict diagnostics

Melodic DWA scores a sampled local rollout against path and goal grids,
obstacle cost and the heading objective. The generic sampler enumerates
velocity combinations, and the scorer retains the first equal-cost best
sample. It has no rule that a forward target must command a longitudinal
component. At the Phase 6 crawl accelerations, the first rollout
displacement can be comparable to one 50 mm costmap cell, so equal or
nearly equal rankings are plausible. The original realistic-room
forward request produced an observed lateral command. The new comparison
keeps the loaded DWA limits and costs fixed while comparing the permitted
lateral sample axis and a directional rejection policy. The policy rejects
`abs(v_y) > 0.5 v_x` without projecting or clipping a command. Steering,
turning and lateral motion in these tests are idealized model capabilities.

The guard checks proposed output for six finite components, planar-only
motion, no reverse, combined planar norm at most 0.025 m/s and absolute yaw
at most 0.12 rad/s. It checks wall-time receipt and ROS stamps on scan, pose,
route and costmap, plus covariance, active goal state, cancellation and
terminal reports. A stale pose, rejected route, blocked sweep or synthetic
inhibit produces zero with an explicit reason. The native Twist lacks a
source stamp, so Twist freshness is measured from receipt with a one-message
queue and a 0.35 s wall deadline. It cannot reveal delay before receipt.
The authorization, feedback and watchdog settings in the motion supervisor
remain in force. The guard's only output is the reference diagnostic topic.
An action-tagged planner message and stamped Twist would strengthen source
association before any future actuator integration.

## Blind zones and interface

The original Gazebo captures demonstrate marks on tall visible boxes and
missed 45 mm obstacles and masked boxes. The synthetic ray probes add
controlled range and occlusion examples. At the same 160 mm scan height
and 120 mm minimum range, the tall target generated 57 rays. The low toy
and the fully inside-minimum-range target generated zero. An intervening
box produced 153 rays while hiding every target return. Masking the
forward 181 rays removed every tall target return. These probes model
sensor geometry, not a camera or an evaluation of real-world detection.
A known missing forward sector can be inhibited. A finite return from an
occluder supplies no information about the hidden target.

See the [synthetic rays](synthetic-rays.csv), [guard tests](synthetic-validation.txt),
and [Phase 7 interface and architecture](../../PHASE7_INTERFACES.md).

## Runtime results

The [attempt inventory](attempts.txt) retains 12 launches. The first
pilot remained pending because the client had not waited for the action
server connection. The first full acquisition reached its nominal goal
and ran the data-loss checks, then failed in trial bookkeeping when a
box height was included in the planar vector. The revised runner waits
for the server and scores only box width and depth in the planar
distance calculation. The complete repeat and the partial acquisition
are both retained.

| Room, initial heading | Profile | Validated longitudinal peak | Validated lateral magnitude | Result |
| --- | --- | ---: | ---: | --- |
| Simple, +0.25 rad | Restricted | 5.625 mm/s | 0 | Forward |
| Simple, +0.25 rad | Holonomic | 11.250 mm/s | 8.750 mm/s | Mixed |
| Simple, +0.25 rad | Holonomic with forward cone | 0 | 0 | Rejected lateral-dominant proposals |
| Realistic, −0.35 rad | Restricted | 11.250 mm/s | 0 | Forward |
| Realistic, −0.35 rad | Holonomic | 11.250 mm/s | 8.750 mm/s | Mixed |
| Realistic, −0.35 rad | Holonomic with forward cone | 0 | 0 | Rejected lateral-dominant proposals |

The independent zero-heading checks also generated restricted forward
output in both rooms. The realistic zero-heading replay returned no
route to the sofa-zone goal. It returned a path to the ball-route goal
with −0.059 m surveyed clearance and accepted commands while the
reference was held in place. This confirms the limitation of
occupancy-only validation. The restricted profile is the useful default
for isolated work where forward intent should produce longitudinal
commands. The strict cone suppressed these mixed samples at an
availability cost.

On the complete held-out virtual run, the short nominal goal succeeded
and the invalid goal aborted. The guard emitted no nonzero requests for
the tall-detour, blocked or forward-masked cases. It did accept requests
in the low-toy case, which is a deliberate negative sensing result.
There were zero movement collision entries and two near-clearance entries
from objects placed close to the reference during the blocked and masked
probes. There was no validated motion in either of those near-clearance
windows. This run did not qualify obstacle detour completion.

During synthetic hazard assertion, zero was observed within about 2 ms
and no later nonzero was observed in that intervention. No validated
nonzero requests were observed after stale-stamp injection or elevated
covariance in the respective observation windows. On missing scans, the
last validated nonzero was 0.450 s from relay cutoff, and none occurred
after the registered 0.8 s gate. Cancellation on the initial held-out
forward probe yielded zero within 2 ms. These are software timing
measurements on the reference master.

The complete repeat measured 10 raw over-limit Twist samples and zero
over-limit validated samples. The partial run measured nine raw excesses
and zero validated excesses. Synthetic checks also exercise NaN,
infinity, diagonal overspeed, yaw overspeed, reverse and freshness.
The tight limit intentionally rejects small floating-point excesses.
The smallest recorded bound on accepted sweeps in the complete run was
0.155 m. Archived route validation took about 2.4 ms median and 7.2 ms
P95. Live planning requests took at most 32.6 ms across the acquisitions.
The guard used approximately 9.0–12.1% of one core and 67–68 MiB resident
on the usable reference runs. The standing Gazebo run confirmed zero
validated-topic subscribers, continued disarmed status and about 0.31 mm
peak body excursion.

## Decision

Proceed to isolated Phase 7 interface development. The evidence supports
goal and cancellation plumbing, restricted diagnostic command generation
and synthetic hazard inhibition. Blind zones, geometry-only path
conflicts, detour completion, Phase 3 stopping and recovery, and
long-route localization remain open before any JetHexa motion authority.

- [Runtime summary and scenario outcomes](summary.json)
- [Matched directional probes graph](directional-probes.svg)
- [Held-out raw and validated command trace](simple-heldout-retry/command-trace.svg)
- [Held-out guard decisions](simple-heldout-retry/guard.csv)
- [Gazebo isolation graph](gazebo-standing/ros-graph.json)
- [Personal demonstration](../../PHASE6_REFINEMENT_DEMO.md)
