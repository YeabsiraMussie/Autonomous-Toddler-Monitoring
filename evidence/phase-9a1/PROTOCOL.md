# Integration-readiness protocol

The target workload is 1,800 seconds of continuous reference-model
runtime in an isolated ROS master with no robot_description. Schedule a
75-second synthetic observation, hazard and audio cycle. If the ground
actuation graph is present or the monitor reports a non-reference
command sink, abort. Check hazards independently of speech and caregiver
delivery. Report any nonzero reference command sampled between 0.65 and
1.5 seconds after each hazard. Treat a window with no command samples
as missing evidence. Distinguish hazard state latency from active-goal
cancellation; a hazard with no active goal has no cancellation latency.

Run component fault injections in separate disposable masters. Presence
of a process URI alone is insufficient for a restart check. Require
RPC availability, topic registration, a new message receipt and guard
continuity. Record rejected, incomplete and interrupted runs. The
readiness measurements do not establish physical stopping or long-term
reliability.
