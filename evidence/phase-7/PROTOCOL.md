# Registered Phase 7 development checks

Use separate loopback masters and keep all following output in the Phase 6
reference graph. Check held-reference runs before enabling virtual movement.
Use a 1.00 m observation distance, 0.12 m range band, 0.38 m base child
exclusion radius, uncertainty expansion and a robot radius of 0.295 m.
These are simulation design parameters.

Require zero validated nonzero output after 0.65 s from a target fault,
hazard or pose/scan invalidation. Cancel an active goal within 0.65 s of
the same event. Require three valid samples before resumption and at least
2.0 s between goal sends. No repeated request to an unchanged unreachable
target. Require goal distance from the tracked target greater than the
combined exclusion radius and a positive swept-map clearance. A completed
nominal observation should leave center distance within 0.15 m of its
1.00 m target range. Report current separation and independent survey
clearance as distinct metrics. Timings include ROS transport in this VM.

Sequence includes stationary, away, approaching, lateral direction change,
inaccessible area, target loss and reacquisition, confidence fluctuations,
delay, missing metric depth, conflicting ID, uncertainty, LiDAR loss and
synthetic hazards. Keep every attempt. Compare both rooms without retuning.
The initial simple smoke test is an integration trial. Record planner
outcomes, failed states and movement completion independently.

Following commissioning additionally uses at least 0.32 s of uninterrupted
valid acquisition and an observed-speed allowance over the target freshness
window. A three-sample burst between fixture dropouts cannot authorize
a goal. The away profile travels nominally 0.21 m so it crosses the
0.12 m standstill band by design.
