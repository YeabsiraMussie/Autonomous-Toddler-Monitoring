# Phase 7 navigation and perception interface proposal

This document defines contracts for isolated software development. The
target adapter, metric detection adapter and following state machine are
future work. Phase 6 has a synthetic inhibition input and a reference
motion consumer. Navigation and following authorization on the JetHexa
supervisor remain disabled.

```mermaid
flowchart LR
    I["Future RGB detections"] --> P["Observation and confidence adapter"]
    C["Calibrated metric depth, if available"] --> P
    P --> F["Future follow-state decision"]
    F -->|"Observation pose or cancel"| N["move_base action"]
    F -->|"Target lost"| H["Future inhibition manager"]
    P -->|"Metric hazard or unlocalized hazard"| H
    M["Saved occupancy and LiDAR costmap"] --> G["Swept-path and command guard"]
    L["Localization pose and covariance"] --> G
    N -->|"Plan, status and raw Twist"| G
    H -->|"Inhibit or trusted clearance"| G
    S["Synthetic Bool fixture"] --> G
    G -->|"Validated diagnostic Twist"| R["Isolated planar reference"]
    G -->|"Reason and freshness"| F
    J["JetHexa motion supervisor"] --> K["JetHexa gait"]
```

## Proposed data contracts

| Interface | Type and minimum fields | Use |
| --- | --- | --- |
| Target observation | Proposed `TargetObservation` with `std_msgs/Header header`, `string track_id`, `float32 confidence`, pixel ROI, optional metric pose with covariance and validity flag | Header time is image acquisition and frame is the calibrated optical frame. Validate finite confidence in [0,1], source age, monotonic track time and identity continuity. Image coordinates stay in pixels. |
| Requested observation position | `geometry_msgs/PoseStamped` in `map`, sent as `move_base_msgs/MoveBaseAction` goal by the future adapter | A chosen observation vantage point with verified free footprint and clearance. An RGB box cannot supply this pose. Metric range must come from calibrated depth, stereo, or another validated metric source and a time-aligned transform. |
| Goal cancellation | Cancel the specific move_base goal with its `actionlib_msgs/GoalID` | Used on target loss, inhibit assertion, invalid localization and explicit operator cancel. Treat terminal status as completion of the action, not physical stop confirmation. |
| Target loss | Proposed event with header stamp, track id and enum for timeout, occlusion or identity uncertainty | End target authorization and cancel the associated goal. Stale observations need the same loss handling as explicit absence. |
| Localization validity | `PoseWithCovarianceStamped` plus timestamp and validity checks | Apply frame, source, freshness and uncertainty checks. Invalid or stale localization inhibits the requested motion. |
| Hazard observation | Proposed `HazardObservation` with header, source, confidence, validity duration, flag for metric validity and optional metric footprint/covariance | Only a calibrated time-aligned metric obstacle can feed a metric map layer. A credible unlocalized hazard can request inhibition. Unknown depth remains unknown. |
| Inhibition | Synthetic test topic `/phase6/synthetic/hazard_inhibit` uses `std_msgs/Bool`. Proposed future request includes source identity, timestamp, unique event id and explicit assertion/release. | A production adapter should serialize arbitration. One source cannot clear another source's inhibit. Stale or lost hazard-health heartbeats need a fail-closed policy. The current Bool has no validated provenance or lease and is for synthetic tests. |
| Navigation status | `/move_base/status`, action result, and diagnostic JSON on `/phase6/validation/status` | Report goal identity and terminal outcome through the action. Guard status carries simulation stamp, reason and available signed clearance. Keep planner, authorization and motion feedback distinct. |

The future adapter should publish goals and cancellation only. The
guarded Twist topic belongs to the virtual master and has no actuator
bridge. A future request to enable gait execution requires a separately
approved interface that preserves validation and the existing motion
supervisor, including its own authorization, feedback and timing
requirements.
