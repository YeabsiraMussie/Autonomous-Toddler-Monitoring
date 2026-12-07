# 1. Child tracking, pose and risky action

## Producer handover

The tracker team supplies one selected track, a documented confidence
definition, image dimensions and crop lineage, acquisition timestamps,
tracking heartbeat, and an explicit loss signal. The pose/action team
supplies a stable target identifier, permitted action vocabulary,
evidence time interval, confidence interpretation and severity mapping.
Publish anonymized track identifiers. Keep image and child identity data
outside the evaluation logs.

| Field | Required for handover | Current Phase 9A.1 mapping |
|---|---|---|
| Target ID and continuity | Required on all observations. Keep the same ID across a continuous identity track. Explicitly invalidate before selecting a different track. | `TargetObservation.target_id`. The synthetic test route accepts only `synthetic-child`. |
| Timestamp and observation frame | Required at image acquisition, including image-only samples. Preserve clock domain and source frame. | `header.stamp`, `header.frame_id`. ROS time. |
| Detection confidence and visibility | Finite [0,1], documented validation population and calibration, explicit visibility. | `confidence`, `visible`. Fixture threshold 0.75. |
| Bounding box and image dimensions | Required for image reports. Full source image width/height and crop/resize metadata must accompany pixel ROI in the producer contract. Use top-left origin, integer pixel offsets, positive size and in-bounds extents. | `has_image_roi` and `image_roi`. Source dimensions must come from the matching `sensor_msgs/Image` or camera metadata. Current adapter only checks a nonempty ROI, not image bounds. |
| Metric position | Optional. Provide a traceable calibrated range source. Position must be expressed in metres with a matching stamp and frame. | `has_metric_position`, `metric_position`. The current adapter admits same-stamp `map` coordinates only. |
| Position uncertainty | Required with a metric point. Provide covariance and quality metadata in the producer interface and map to a conservative planar one-sigma scalar. | `position_sigma_m`, bounded to [0,0.12] m in this fixture. |
| Loss and health | Required. Mark invisible immediately on observed loss. Stop publishing metric samples on transport failure. Publish periodic healthy/unhealthy heartbeats with a stable source name. | Invisible target, observation timeout, `PerceptionHealth` on the health input. The adapter emits `/phase7/target_lost` for a rejected active track. |
| Pose/risky action | Event ID, target ID, action name, confidence, severity, acquisition/end stamp, start stamp or duration, associated observed monitoring state. | `MonitoringEvent.id`, `event_type` of `pose_estimate` or `risky_action`, `hazard_type` as subtype, `confidence`, `severity`, `header`. Target ID and duration need a versioned metadata envelope before real integration. Current HRI state is carried downstream with the caregiver record. |

A detector score, association confidence and position uncertainty have
different units and failure modes. Document the score that the adapter
receives and establish its threshold with held-out teammate data. The
current thresholds qualify only the synthetic fixture. The following
state machine independently bounds target jumps and requires acquisition
dwell before any goal is generated.

## Coordinate and clock agreement

Optical camera coordinates commonly use right/down/forward axes. Submit
the original acquisition stamp and identify the optical frame rather
than conflating it with `base_link`. A metric producer must identify
intrinsics, distortion, depth-to-RGB registration, camera-to-base
extrinsics, units and synchronization. Resolve
`map ← odom ← base_link ← camera optical frame` at the observation
timestamp. Pass uncertainty through that transform, including
localization and range error. Treat missing TF, stale transforms,
incorrect depth registration or range outliers as image-only or lost.
The current adapter rejects unresolved coordinates rather than doing
online calibration. Bounding-box size alone supplies no range.

Stamps are acquisition/event times in the active ROS clock. They must
advance for each selected producer stream. The CV test adapter allows
the target to be at most 0.45 s old and 0.05 s in the future. Health ages
are limited to 0.75 s in both ROS receipt age and wall time. Monitoring
events may be up to 2.0 s old. Clear buffered observations across an
epoch change. Keep only one target producer on the current CV master.
Same-stamp conflicts, invalid identities and missing fields must fail
closed.

## Current wire examples

Use the existing message versions. The test runner provides fresh
matching stamps and ROS master isolation.

```yaml
# toddler_sim/TargetObservation
header: {stamp: now, frame_id: test_camera}
target_id: synthetic-child
confidence: 0.98
visible: true
synthetic: true
has_image_roi: true
image_roi: {x_offset: 10, y_offset: 20, width: 60, height: 120}
has_metric_position: false
```

A metric sample sets `has_metric_position: true`, includes
`metric_position.header: {stamp: same acquisition stamp, frame_id: map}`,
`metric_position.point: {x: 1.0, y: 0.0, z: 0.0}` and
`position_sigma_m: 0.03`. Do not send two independently generated
`now` stamps. A valid image-only sample remains useful for observing the
interface but supplies no navigation target.

[Message source](../../msg/TargetObservation.msg) ·
[Health message](../../msg/PerceptionHealth.msg) ·
[Executable synthetic tests](../../scripts/phase9a1_contract.py)
