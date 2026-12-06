# Phase 6 navigation qualification

Phase 6 starts from Phase 5 commit `ef5297d`. Navigation 1.16.7 was built in a user-space catkin overlay from the same Melodic source revision as the AMCL overlay. The VM retains Ubuntu 18.04, Gazebo 9, the installed Melodic costmap dependencies, and its prior timekeeping settings. See the [environment](environment.txt) and [build record](navigation-build.txt).

The [provisional protocol](PROTOCOL.md) was recorded before the held-out run batch. The [crawl profile rationale](CRAWL_CHANGE.md) records the one targeted DWA change prompted by the original profile. The [attempt log](attempts.txt), case folders, actual poses, paths, velocity records and ROS graphs preserve the run outcomes. The `complete` field means the capture finished. The planning and motion gates are scored separately.

The stationary tests retain the saved Phase 4 maps, Phase 5 AMCL and the raw odometry relay. Only AMCL published `map -> odom`. The ROS graphs record the planner's sole Twist destination and the subscriber set. The experiment clients also checked that the supervisor denied a navigation lease and stayed disarmed. Gazebo reference observations were used to measure body excursion. The initial pilot used the simple room's original Phase 5 spawn. The closest known-free raster boundary was about 0.15 m away there, so the footprint overlapped inflated unknown space. The following simple-room cases spawn at `(-0.75, 0.30)`, which has about 0.85 m center-to-boundary raster clearance. The calibrated map and unknown-space policy were held fixed.

## Static maps, footprint and obstacles

The [footprint record](footprint.json) measures a 218 × 167 mm central body and up to 269 mm radial extent in two sampled gait-drain sequences. The qualification uses a 0.280 m polygon circumradius, 0.010 m padding and a 0.295 m circumscribed disk for reference scoring. The 0.080 m extra clearance target reflects Phase 5 localization error and the earlier bounded stop-distance target. It is an engineering margin for planning experiments.

The offline audit checks each path at intervals of at most 20 mm against the world survey. Rectangular bounds enclose cylindrical and spherical collision primitives for conservative scoring. It also checks footprint overlap with saved non-free raster squares. Early `global.csv` captures reported the box-only survey online. The aggregate `summary.json` recomputes the full survey for all saved paths and scores the separate inserted-obstacle cases against their actual placement.

The moving-box test shifted an added model in five steps while a dry-run goal was active. The tall box was detectable in unobstructed scans, while the 45 mm box was below the roughly 160 mm scan plane. The masked-scan run suppressed the forward 90° sector. It missed the tall and low boxes and accepted a path to the close-block goal in that masked sector. These are sensing failures with the available planar scan. The measured costmap response reports marking and clearing. The surveyed paths give a separate test of whether a proposed route actually clears the object's extent.

## Reproduce the evaluation

With the overlays and loopback session configured as in the [demonstration](../../PHASE6_DEMO.md):

```zsh
cd ~/jethexa_vm/src/toddler_sim
OPENBLAS_NUM_THREADS=1 python3 scripts/evaluate_navigation.py evidence/phase-6
```

The main quantitative artifacts are [the run summary](summary.json), [planning latency](planning-latency.svg), and [reference clearance](surveyed-clearance.svg). Individual case folders contain `global.csv`, `path_points.csv`, `goals.csv`, `velocity.csv`, and applicable scan, costmap, pose and event telemetry.

## Findings across the stationary cases

Across the eight main stationary cases, NavFn returned 49/68 plans to
free-pixel destinations and zero plans for 38 invalid-pixel destinations.
Some free pixels were inside the inflated costmap boundary or unreachable
from the selected start. All returned static plan endpoints met the
endpoint tolerance, and the per-run P95 planning latency stayed below
51 ms. The conservative geometry audit found overlap in three of the 49
returned routes. The swept-disk raster audit found one route overlapping
saved non-free cells. The successful simple short route used to admit the
reference experiment had more than 0.08 m surveyed clearance.

In the stationary crawl checks, the simple-room restricted forward goal
generated 5.625 mm/s forward with zero lateral velocity, and a separate
turn goal generated yaw up to 0.09 rad/s. The realistic-room holonomic run
generated up to 8.75 mm/s lateral velocity on several goals, including the
forward goal. This directional behavior needs further validation. A
turning setpoint or a local rollout does not demonstrate that the gait
can track it. The maximum recorded stationary Gazebo body excursion was
about 1.2 mm. There were zero controller subscriptions to the diagnostic
velocity output.

The visible tall and close boxes were marked in 0.15–0.76 simulation
seconds across stationary tests. The observed close-block marks cleared
within 0.21–0.63 seconds after deletion. The tall probe could have
cleared before deletion because its model had already moved. In the
verified simple crawl run, a changed global path was observed 0.15
seconds after the tall model began moving. Its prior detour still
overlapped the full inserted box in the conservative survey. The low box
also lay on proposed trajectories. Obstacle marking, route change and
swept-volume clearance are therefore distinct outcomes.

The 181-ray forward mask prevented detection of the inserted boxes in
that sector. The stale-stamp case forwarded zero scans and issued zero
nonzero commands. Across cases with command output before scan loss, the
first diagnostic zero arrived in 0.52–0.64 simulation seconds, with no
new nonzero commands after one second. These are planner output times.
Physical stopping remains a separate Phase 3 result.

The nominal global/local costmap update settings were 4/8 Hz. Median
published costmap intervals in the verified stationary crawl cases were
0.50/0.25 simulation seconds. The stationary runs observed real-time
factors from 0.54 to 0.85 and move_base CPU from about 8.4% to 11.6% of one
core. The main-run counts exclude the initial pilot and the two crawl
labels whose arguments had failed to propagate. Those acquisitions
remain in the individual tables and case folders.

## Global planning results

The free-goal column counts endpoints in free saved pixels. Inflation,
robot start feasibility and geometry still govern whether a route exists.
The last column audits the minimum signed surveyed clearance after the
0.295 m diagnostic disk is applied. Path endpoints, lengths and sampled
routes are recorded individually.

| Case | Free-pixel plans returned / attempted | Invalid-pixel plans returned / attempted | P95 wall ms | Same short route on repeat | Minimum surveyed m |
| --- | ---: | ---: | ---: | --- | ---: |
| pilot | 3/8 | 0/5 | 25.7 | no | 0.349 |
| simple-restricted | 6/8 | 0/5 | 40.3 | yes | 0.125 |
| realistic-restricted | 6/9 | 0/4 | 29.1 | yes | -0.038 |
| simple-holonomic | 6/8 | 0/5 | 42.3 | yes | 0.125 |
| realistic-holonomic | 6/9 | 0/4 | 50.5 | yes | 0.151 |
| realistic-masked | 6/9 | 0/4 | 48.8 | yes | -0.038 |
| simple-stale | 6/8 | 0/5 | 26.8 | yes | 0.125 |
| simple-crawl-restricted | 6/8 | 0/5 | 19.1 | yes | 0.125 |
| realistic-crawl-holonomic | 6/9 | 0/4 | 22.1 | yes | -0.038 |
| simple-crawl-verified | 6/8 | 0/6 | 42.4 | yes | 0.125 |
| realistic-crawl-verified | 7/9 | 0/5 | 37.4 | yes | -0.100 |
| virtual-simple | 6/8 | 0/6 | 97.6 | yes | 0.125 |


## Stationary local planning and compute

Translation columns report commanded planar speed, and the lateral column
reports the largest lateral component anywhere in that run. The
diagnostic output was disconnected on all stationary experiments.

| Case | Forward-goal translation m/s | Lateral-goal translation m/s | Maximum lateral m/s | Maximum yaw rad/s | move_base CPU, % of one core | Resident MiB | RTF |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pilot | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 9.7 | 31.2 | 0.62 |
| simple-restricted | 0.0000 | 0.0000 | 0.0000 | 0.0350 | 9.6 | 31.4 | 0.54 |
| realistic-restricted | 0.0000 | 0.0000 | 0.0000 | 0.0350 | 8.7 | 31.8 | 0.80 |
| simple-holonomic | 0.0044 | 0.0000 | 0.0044 | 0.0350 | 10.8 | 31.1 | 0.63 |
| realistic-holonomic | 0.0044 | 0.0044 | 0.0044 | 0.0350 | 11.3 | 31.4 | 0.63 |
| realistic-masked | 0.0000 | 0.0000 | 0.0000 | 0.0350 | 10.3 | 31.5 | 0.64 |
| simple-stale | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 8.4 | 28.4 | 0.85 |
| simple-crawl-restricted | 0.0000 | 0.0000 | 0.0000 | 0.0350 | 8.7 | 31.3 | 0.76 |
| realistic-crawl-holonomic | 0.0044 | 0.0044 | 0.0044 | 0.0350 | 10.5 | 31.1 | 0.84 |
| simple-crawl-verified | 0.0056 | 0.0000 | 0.0000 | 0.0900 | 8.8 | 31.2 | 0.57 |
| realistic-crawl-verified | 0.0088 | 0.0088 | 0.0088 | 0.0900 | 11.6 | 31.4 | 0.59 |


## Stationary obstacle response

| Case | Obstacle | Marked | Mark sim s | Clear sim s at original probe | Surveyed clearance against insert m |
| --- | --- | --- | ---: | ---: | ---: |
| pilot | tall | yes | 0.62 | 0.00 | — |
| pilot | low | no | — | — | — |
| pilot | close-block | yes | 0.50 | 0.63 | — |
| simple-restricted | tall | yes | 0.15 | 0.00 | -0.175 |
| simple-restricted | low | no | — | — | -0.377 |
| simple-restricted | close-block | yes | 0.44 | 0.44 | — |
| realistic-restricted | tall | yes | 0.47 | 0.00 | -0.174 |
| realistic-restricted | low | no | — | — | -0.353 |
| realistic-restricted | close-block | yes | 0.35 | 0.21 | — |
| realistic-masked | tall | no | — | — | -0.331 |
| realistic-masked | low | no | — | — | -0.331 |
| realistic-masked | close-block | no | — | — | -0.485 |
| simple-crawl-restricted | tall | yes | 0.66 | 0.00 | -0.180 |
| simple-crawl-restricted | low | no | — | — | -0.360 |
| simple-crawl-restricted | close-block | yes | 0.61 | 0.51 | — |
| simple-crawl-verified | tall | yes | 0.39 | 0.00 | -0.186 |
| simple-crawl-verified | low | no | — | — | -0.358 |
| simple-crawl-verified | close-block | yes | 0.76 | 0.33 | — |


## Isolated reference outcome

| Goal | Action state before cancellation or on terminal event | Elapsed reference s | Displacement m | Worst clearance m | Collision / near-collision entries |
| --- | --- | ---: | ---: | ---: | ---: |
| virtual-forward | succeeded | 33.52 | 0.207 | 0.540 | 0 / 0 |
| virtual-side | succeeded | 32.76 | 0.137 | 0.431 | 0 / 0 |
| virtual-invalid | aborted | 3.30 | 0.000 | 0.431 | 0 / 0 |
| virtual-cancel | active | 2.01 | 0.038 | 0.431 | 0 / 0 |
| virtual-blocked | active | 3.01 | 0.000 | 0.042 | 0 / 1 |
| virtual-localization-loss | active | 3.00 | — | — | 0 / 0 |
| virtual-after-localization-return | succeeded | 3.25 | 0.055 | 0.434 | 0 / 0 |

### Reference observations

The [admission check](virtual-admission.json) identifies the independently
audited simple short route used to admit the virtual run. The reference
completed the forward and oblique goals in 33.52 s and 32.76 s and
completed a third goal after localization was restored. Peak deviation
from the initial global route was 0.105 m and 0.052 m on the first two
goals. The invalid goal aborted. The active cancellation produced a zero
in 0.243 s. The blocked-goal and localization-loss windows produced no
nonzero commands. After the block was removed, NavFn returned a 0.419 m
route. The reference recorded zero collision entries and one
near-collision entry when the blocker was placed about 0.042 m from the
stationary disk. It did not move during that blocked goal.

One of 300 reference output samples reached 0.025070 m/s, 0.000070 m/s
above the 0.025 m/s ceiling. The idealized integrator's tighter acceptance
guard rejects samples above 0.02501 m/s. The raw planner sample is
retained, so strict velocity compliance remains partial. The reference
move_base process used 15.3% of one core and about 30.8 MiB resident.
The reference runs on a wall-time planar clock with no Gazebo workload.

## Acceptance and readiness

| Area | Outcome |
| --- | --- |
| ROS graph and authorization isolation | Pass. The 11 stationary runs had only the recorder subscribed to planner velocities and navigation authorization was denied. The virtual master had only its reference process and recorder subscribed. |
| Global planning | Functional for clear starts and goals, with timely invalid-goal rejection. Swept-path geometry and raster clearance remain partial. |
| Local planning | The verified crawl profile produced bounded forward and final-heading outputs in the simple room. The realistic holonomic profile favored lateral commands even on its forward request. |
| Costmap and obstacle response | Visible-height marks, clearing, route changes and stale-scan suppression were demonstrated. Missed low and masked hazards, and the detour clearance failures, prevent an obstacle-avoidance qualification. |
| Virtual closed loop | Three goals completed, the invalid goal aborted, and cancellation and data-loss scenarios were contained on the reference master. One near-collision entry and a small raw speed-cap excursion remain in the record. |
| Actual JetHexa navigation | Deferred. None of the stationary trials routed a planner command to the gait. Phase 3 locomotion, stop reliability, fault recovery and odometry remain unqualified. |

Continue isolated planning work. Before seeking Phase 6G approval, add
coverage or enforceable exclusions for hazards below the scan plane,
validate returned routes against an independent swept-volume check, and
resolve directional command selection and strict command bounds. Then
qualify long-route localization and the supervisor's stop and recovery
performance under the intended navigation workload. Reference-model
arrivals provide no measurement of a JetHexa gait's tracking or stopping.

## Selected artifacts

- [Stationary RViz path and costmaps](simple-crawl-verified/planning-rviz.png)
- [Virtual RViz path and costmaps](virtual-simple/planning-rviz.png)
- [Simple-room path survey plot](simple-crawl-verified/global-paths.png)
- [Realistic-room path survey plot](realistic-crawl-verified/global-paths.png)
- [Stationary diagnostic velocities](simple-crawl-verified/diagnostic-velocity.svg)
- [Virtual pose measurements](virtual-simple/pose.csv) and [goal outcomes](virtual-simple/goals.csv)
- [Stationary ROS graph](simple-crawl-verified/ros-graph.json) and [virtual ROS graph](virtual-simple/ros-graph.json)
