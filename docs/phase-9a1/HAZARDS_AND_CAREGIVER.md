# 2. Environmental hazards and caregiver interface

## Hazard producer contract

Supply an event ID stable across updates, a hazard taxonomy, source
confidence and its semantics, severity (1 informational, 2 elevated,
3 critical), source acquisition time, observation frame, image
dimensions/ROI when image evidence exists, and metric location and
uncertainty only when calibrated. Supply an independent motion
inhibition request with an explicit source and lifecycle. A report
observed only in image space may justify inhibition under a reviewed
policy. It supplies no metric obstacle position.

The current `MonitoringEvent` supports ID, stamp/frame, event type,
hazard subtype, confidence, severity and synthetic flag. It does not
carry image geometry, metric location, covariance, track ID or duration.
Keep these in the teammate producer or a versioned companion message;
the production acceptance review must bind those fields to the event ID
before a future live bridge. On the synthetic CV master, a fresh valid
hazard asserts the existing independent Boolean inhibition channel. An
explicit fixture reset clears it. An event delivery or acknowledgement
cannot clear it. The test Boolean is a single aggregate fixture rather
than a multi-producer hazard adjudicator. Production requests will need
source identity, simultaneous-hazard arbitration, expiry/clear rules and
behavior during sensor outage.

```yaml
# toddler_sim/MonitoringEvent on /phase9a/perception/event
header: {stamp: now, frame_id: test_camera}
id: handover-hazard-001
event_type: hazard
hazard_type: synthetic_floor_hazard
severity: 3
confidence: 0.99
synthetic: true
```

Reject invalid severity, nonfinite/low confidence, blank IDs, replayed
timestamps and unsupported event types. Keep separate IDs for concurrent
hazards. The current adapter retains a bounded duplicate history and
distinguishes duplicate and changed-content conflicts. A cleared report
must use the fixture's explicit reset service topic, never a reused
event with altered semantic fields.

## Caregiver consumer contract

| ROS interface | Meaning and responsibilities |
|---|---|
| `/hri/caregiver`, `toddler_sim/CaregiverEvent` | HRI published a structured event on the local ROS graph. Track ID, event stamp and publication stamp, type/subtype, severity, confidence, synthetic flag, monitoring state, response key and playback outcome. `acknowledged` remains false for the existing producer. |
| `/phase9a/caregiver`, `toddler_sim/CaregiverSnapshot` | Local console subscriber received the event and added current integration readiness, operating mode, target status, hazard status, guard reason and lifecycle. This is a context snapshot from separately sampled streams. It may lag the immediate fault transition. |
| `/phase9a/status`, `std_msgs/String` JSON | Supplement with component presence, freshness, resource samples and ROS graph isolation status. Consumer should enforce its own reception timeout. |
| `/phase9a1/mock/ack`, `toddler_sim/CaregiverAcknowledgement` | Test-only receipt with event ID, consumer ID, stamp, synthetic flag and outcome `received_by_mock`. It does not indicate a human acknowledgement. |
| Future authenticated application acknowledgement | Teammate publishes or stores deduplicated receipt/delivery and separately records operator acknowledgement with event ID, timestamp and authenticated actor. Agree on transport, delivery retry, retention and privacy rules. The current mock does not define remote delivery. |

Use the event ID as the deduplication key. Treat playback lifecycle updates
as updates to an existing record, not new hazards. Preserve pending,
completed, interrupted, suppressed, synthesis/ALSA failure and
caregiver-only outcomes. Use source IDs or backend idempotency across
process restarts. The ROS recorder and console are local telemetry
consumers. Their availability is independent of the navigation guard.

The mock consumer consumes snapshots, appends a local JSONL receipt and
sends one synthetic acknowledgement per retained event ID. It cannot see
or modify authorization or inhibition. Real acknowledgement must use the
application's authenticated workflow. Keep child images, names and live
voice out of the event logs unless separately authorized.

[Source event](../../msg/CaregiverEvent.msg) ·
[Context snapshot](../../msg/CaregiverSnapshot.msg) ·
[Mock acknowledgement](../../msg/CaregiverAcknowledgement.msg) ·
[Executable mock](../../scripts/phase9a1_caregiver_mock.py)
