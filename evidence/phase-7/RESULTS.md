# Phase 7 isolated following evidence

The branch starts from `b76fe40`. Experiments used the original saved
maps, NavFn and DWA and the Phase 6 diagnostic reference. Acquisition
and hazard logic are new. Sensor and navigation blind zones, Phase 3
qualification and operational raw odometry retain their prior scope.

The [registered protocol](PROTOCOL.md) defines freshness, range,
goal rate and inhibition gates. The first four runs are commissioning
and scenario checks. Two used a held reference and measured zero
reference displacement. Two enabled only the planar integrator. The
first simple hold released a goal after a three-frame burst during
intermittent detection. The strengthened acquisition dwell eliminated
that behavior in both held-out runs. The same final parameters were
used at independently chosen starts in the two playrooms. All six
captures remain in the [attempt log](attempts.txt). The separate
unleased RViz-style request initially showed zero commands without a
confirmed active action, so it does not establish the lease gate by
itself.

## Held-out outcomes

| Measure | Simple | Realistic |
| --- | ---: | ---: |
| Nominal reposition completions | 1/1 | 1/1 |
| All action completions / requests | 1/10 | 1/10 |
| Deliberately canceled test actions | 9 | 9 |
| Completed observation-pose position error | 69.6 mm | 66.0 mm |
| Center separation at nominal completion | 1.070 m | 1.066 m |
| Minimum paired synthetic-target separation | 0.872 m | 0.868 m |
| Minimum measured interval between goal sends | 2.57 s | 2.52 s |
| Goal requests per minute across the script | 10.56 | 10.66 |
| Target-driven replacement transitions | 1 | 1 |
| Maximum active-goal fault cancellation latency | 0.520 s | 0.405 s |
| Last nonzero output after LiDAR cutoff | 0.402 s | 0.363 s |
| Last nonzero output after publisher silence | 0.386 s | 0.407 s |
| First goal after temporary occlusion cleared | 0.570 s | 0.610 s |
| Reference collision / near-clearance entries | 0 / 0 | 0 / 0 |
| Minimum surveyed reference clearance | 0.555 m | 0.606 m |
| Following process CPU, percent of one core | 9.3% | 10.1% |
| Following process resident memory | 69.1 MiB | 69.7 MiB |

The scripts deliberately interrupt most actions to test inhibition.
The short nominal completion scores use the reference pose and a
separate un-noised synthetic target stream. The follower subscribes
only to the observation stream. The reference survey checks Gazebo
geometry offline and is separate from operational route validation.
This is short reference motion, with maximum displacement around
0.147 m and 0.161 m across the two held-out acquisitions.

No recorded held-out fault window retained nonzero output at or beyond
0.65 s. Active synthetic hazard canceled both goals in about 2 ms.
Occlusion canceled the active goals in 28–60 ms and entered the
debounced lost state around 0.361 s. A silent publisher entered the
lost state at 0.714–0.720 s. Its motion lease and goal were revoked
earlier, within 0.405 s in the measured runs. Synthetic hazards were
asserted during stationary observation, active following, planning,
replacement and reacquisition windows. The recorder confirmed the
planning and replacement transitions in both held-out runs and
observed zero new goals during those hazard windows.

Both runs produced no goals during intermittent confidence, stale
observations, image-only input and conflicting identity. The
inaccessible and out-of-range coordinate probes sent no candidate
action. The inaccessible input exercised the planning-failure hold.
Neither held-out run sent an extra goal for small observation noise
while an active goal remained unchanged. The geometry and action
checks cannot establish general detour or long-range tracking
performance. The near-furniture and occlusion events used synthetic
target trajectories and visibility changes in the furnished maps.

Both held-out captures show no validated speed-limit excursions,
reverse commands or pure spins. The stationary Gazebo check showed
idle, null source, clear latch and no consumers of the validated
command topic. No JetHexa movement experiment occurred in Phase 7.

## Readiness

The ROS observation schema, observation-position selection, action
lifecycle, state reporting and inhibition paths are ready for
isolated perception adapter development. The current launch accepts
only synthetic observations. A pipeline for real observations needs
validated acquisition timing, metric range and frame alignment,
identity continuity, confidence calibration and evidence on
occlusion and camera blind spots. Image ROI alone supplies no metric
distance. HRI development can use synthetic events and the reference
status interfaces. Physical interaction and JetHexa motion still
depend on the previous qualification limits and a separately reviewed
authority design.

- [Machine-readable outcomes and fault timing](summary.json)
- [Simple held-out screenshot](simple-heldout/live-following.png)
- [Simple validated speed](simple-heldout/validated-speed.svg) and [target separation](simple-heldout/target-range.svg)
- [Realistic validated speed](realistic-heldout/validated-speed.svg) and [target separation](realistic-heldout/target-range.svg)
- [Raw simple target](simple-heldout/observations.csv) and [following state](simple-heldout/states.csv)
- [Architecture and transitions](../../PHASE7_FOLLOWING.md)
- [Personal demo](../../PHASE7_DEMO.md)

The direct action check subsequently observed an active unleased action
and the guard's `following_lease_missing` reason. All 23 sampled
validated commands in that window were zero. [Direct lease-gate capture](unleased-action/check.json).
