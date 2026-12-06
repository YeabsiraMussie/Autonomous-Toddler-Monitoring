# Controlled restart recovery

Controller loss and simulation clock rollback revoke the motion lease. A
latched fault with stale feedback still denies reset and authorization. A
controller manager restart alone does not establish the standing hold.
After rollback the Gazebo joint-state producer may continue withholding
fresh low-epoch timestamps.

## Operator procedure

1. Stop command publishers. Record `/motion/status`, including
   `fault_detail`, and retain the run logs. Keep the current latch in place.
2. Stop the affected project roslaunch and wait for its Gazebo, supervisor
   and isolated master to exit. Keep unrelated ROS and Gazebo sessions
   outside this procedure.
3. Preflight the same designated loopback ports. Start a fresh supervised
   launch with `recovery_restart:=true`. This initializes the latch before
   advertising command and authorization interfaces. It cannot import a
   lease from the terminated process.
4. Observe a fresh `idle` status with the `recovery_restart` latch and a
   null source. Idle can be reached only after the existing feedback and
   standing checks pass. If the new instance never reaches a healthy hold,
   leave it latched and investigate the fixture, controller status or host
   load. Failed reset is a failed recovery attempt.
5. Call `/motion/reset` explicitly. Verify the response and a null source.
   Grant the manual lease separately when ready to perform a bounded
   movement. A new lease is disabled throughout the first four steps.

```zsh
cd ~/jethexa_vm/src/toddler_sim
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source scripts/session.zsh
python3 scripts/check_ports.py && roslaunch toddler_sim realistic_playroom.launch recovery_restart:=true gui:=true rviz:=true
```

In a second Zsh terminal with the same environment, inspect the status
before requesting reset.

```zsh
rostopic echo /motion/status
# Stop echo with Ctrl+C after the new latched idle state.
rosservice call /motion/reset
rostopic echo -n 1 /motion/status
```

For an automated proof, first exit the interactive launch on those ports,
then run the bounded restart trial. It verifies that pre-reset commands
and authorization are blocked, reset leaves the supervisor disarmed, and
a separately granted lease can move and return to stationarity.

```zsh
mkdir -p evidence/runtime
TODDLER_LINEAR_SPEED=.02 scripts/qualify_suite.zsh evidence/runtime/restart-proof trial proof recovery_check .7 realistic_playroom recovery_restart:=true
```

A successful restart procedure does not qualify the physical stop envelope.
It also does not imply automatic in-place recovery or fault persistence
through an arbitrary launch command. Use the explicit guarded restart
option for fault recovery.

## Repeated simulation evidence

Three valid clock rollbacks latched and produced zero fresh joint
samples in the new epoch. All three denied authorization and reset in
place. Two valid controller losses latched and denied authorization.
The position controller restart succeeded in both, but neither recovered
a verified standing hold or allowed an in-place reset. An additional
controller-loss attempt stopped before injection because startup standing
was not confirmed.

Five of seven guarded fresh-start probes completed the entire sequence.
Four followed successful fault injections, with two clock and two
controller cases. The fifth was a guarded restart rehearsal after an
invalid injection. In the five completions, both pre-reset probes were
blocked, explicit reset succeeded only after fresh standing, commands
still could not move the robot after reset alone, and separate manual
authorization enabled motion followed by stationarity.

Two fresh-start attempts remained incomplete. The first exposed a missing
event argument in the test client after the latch had blocked
authorization. The corrected retry reached a standing phase but did not
confirm the hold. Both records are retained. The tested procedure is
fail-closed and repeatable when the new launch can establish a healthy
hold. It does not guarantee that every startup fixture or VM workload
will allow recovery.
