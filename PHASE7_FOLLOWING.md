# Phase 7 following software

The node consumes the Phase 7 observation contracts and runs with
`following_reference.launch` on a fresh loopback master. The launch
uses either the simple or realistic saved playroom, with synthetic
LiDAR on the planar reference. The optional proxy in RViz represents
a synthetic target, with no image detector or identity estimator.

```mermaid
flowchart LR
    T["Labelled synthetic target<br/>TargetObservation"] --> F["Following state and goal manager"]
    M["Saved map plus lethal costmap"] --> F
    P["Reference pose, covariance and scan"] --> F
    H["Synthetic hazard input"] --> F
    H --> G["Phase 6 guard plus Phase 7 lease"]
    F -->|"Plan query, goal or specific cancel"| N["NavFn and DWA"]
    N -->|"Action state, path and raw Twist"| G
    F -->|"Goal ID, target disk, short lease"| G
    G -->|"Validated diagnostic Twist"| R["Planar reference only"]
    F --> V["RViz markers and status"]
    J["Separate Gazebo master"] --> S["Disarmed JetHexa supervisor"]
```

## Observation and status contracts

| Topic | Type | Meaning |
| --- | --- | --- |
| `/phase7/target` | `toddler_sim/TargetObservation` | Acquisition stamp and observation frame, target ID, confidence, visibility, optional image ROI, optional time-aligned metric point in map, and position standard deviation in metres. The current execution profile requires the synthetic tag and fixture ID. |
| `/phase7/target_lost` | `std_msgs/String` | Explicit loss for the exact active target ID. Silence, stale data and invalid observations also revoke permission. |
| `/phase6/synthetic/hazard_inhibit` | `std_msgs/Bool` | Synthetic inhibition test. Assertion outranks planning, and release requires fresh acquisition. |
| `/phase7/permit` | `toddler_sim/FollowingPermit` | Internal stamped lease bound to the exact move_base action ID. Carries the metric target and exclusion radius. The Phase 6 guard tests the route and command rollout against it, in addition to its own checks. |
| `/phase7/status` | `std_msgs/String` | JSON with state, reason, goal and action status, target, hazard state, localization validity and latest guard reason. |
| `/phase7/synthetic/reference_position` | `geometry_msgs/PointStamped` | Un-noised synthetic reference for evaluation. The follower has no subscription to it. |

The metric observation must have bounded finite coordinates and uncertainty,
confidence in [0.75, 1], a consistent identity and a fresh monotonically
increasing stamp. Both message stamps must match. Jump validation bounds
coordinate changes by elapsed time, with a small allowance for measurement
variation. Image-only input is kept structurally distinct and cannot
authorize a metric goal. A future perception adapter must resolve the
metric position from calibrated depth or another qualified range source and
a time-aligned transform. The current execution profile is commissioned for
synthetic data. The [Phase 6 interface proposal](PHASE7_INTERFACES.md)
describes the remaining trust, provenance and inhibition arbitration work.

## State transitions

```mermaid
stateDiagram-v2
    Idle --> Acquisition: target observed
    Acquisition --> Observation: stable detections and in range
    Acquisition --> Planning: stable detections and outside range
    Observation --> Planning: repositions within available space
    Planning --> Following: feasible pose and exact action issued
    Planning --> Failure: no feasible pose or deadline
    Following --> Planning: meaningful target shift and confirmed cancel
    Following --> Completion: matching successful action
    Following --> Failure: timeout, path blocked or action fails
    Following --> Observation: approaching target or inner range
    Following --> Lost: invalid, hidden or stale observation
    Lost --> Acquisition: fresh observations return
    Completion --> Planning: meaningful new target position
    Any --> Hazard: synthetic inhibition
    Any --> InvalidLocalization: stale or uncertain pose
    Hazard --> Acquisition: release and fresh observations
    InvalidLocalization --> Acquisition: healthy pose and fresh observations
```

Hazard, localization and scan or costmap health are evaluated before target
or goal decisions. Invalid data revokes the lease and issues specific action
cancellation. The loss state label has a 0.30 s debounce after detection.
Permission is revoked immediately on detection. Receipt and acquisition
time both limit target age to 0.45 s. Reacquisition requires three valid
observations spanning at least 0.32 s. Lost or inhibited motion yields no
last-position chase. Following holds still inside the inner band, including
on approach, and the guard prohibits reversing, lateral motion and pure
rotation in this launch. Final-heading alignment can therefore remain
unreachable even when a position route exists.

Candidate poses sample seven angles around the robot-facing side of the
target at a nominal 1.00 m radius. The orientation looks at the target.
Candidates require a forward-reachable displacement, an observed raster
line of sight, swept-map clearance and a path outside the target keep-out.
The exclusion radius expands the 0.38 m base value with pose and target
uncertainty, a motion allowance and observed speed over the freshness
window. The guard adds the 0.295 m swept robot disk. The measured clearance
and distance parameters are provisional simulation design values.

A worker queries NavFn with at most one outstanding candidate search.
The main loop can revoke authorization while the worker is busy. Results
are discarded on cancellation, deadline or meaningful target movement.
A nonzero goal update requires a target shift of 0.18 m and a 2.0 s
minimum send interval. Replacement waits for cancellation confirmation.
An unreachable target is held until its measured position changes
meaningfully. The planner action and guard remain independent, and the
internal lease expires within 0.25 s if the follower stops publishing.

Metric map clearance cannot detect the Phase 6 LiDAR blind zones or infer
camera line of sight through unrepresented objects. The reference measures
planar motion and software inhibition. Phase 3 locomotion, stopping and
fault recovery and Phase 6 long-route localization and detours remain
unqualified.
