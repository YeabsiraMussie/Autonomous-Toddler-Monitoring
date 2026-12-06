# Resumed motion-safety qualification

The 30 mm comparison configuration was used for the fault regression.
The default configuration remains 40 mm. Both use the same supervisor,
0.750 s feedback freshness, and 0.500 s command watchdog. The principal
40 mm runs exercise normal cancellation. Neither the stop-time nor
stop-distance targets were changed.

| Probe | Containment and physical outcome |
| --- | --- |
| Normal cancel | Standing confirmed at the end. Physical stop began at 1.63 sim s and 42.4 mm, missing both explicit-stop limits. |
| Publisher termination | Timeout caused a confirmed physical stop at 1.75 sim s and 49.8 mm. Dispatch took 0.560 wall s from the termination marker, above the provisional 0.55 s target. |
| Delayed replay and future stamps | Diagnostics recorded 11 non-increasing replay stamps and four future stamps. The lease expired and the capped-vector trial reached physical stationarity in 1.78 sim s and 40.6 mm. |
| Competing sources | Opposing navigation and following commands and a second authorization were rejected. Two legacy topics had zero connections. Physical stop after explicit cancel took 1.61 sim s and 35.2 mm. |
| Emergency stop | Latch rejected commands and authorization. Reset required a healthy hold and did not rearm the source. Explicit reauthorization restored motion. Physical stop took 1.55 sim s and 26.7 mm. |
| Physics pause | Wall watchdog dispatched at 0.526 wall s, with only 0.04 sim s elapsed. Feedback subsequently faulted and the robot stopped after resume. The measured stop was 1.79 sim s and 54.0 mm. |
| Clock rollback | Latched in 0.069 wall s, with zero fresh joint samples in the new epoch. Reset and reauthorization were denied. Cross-epoch stop metrics are undefined. |
| Controller loss | Latch dispatch took 0.048 wall s. Physical body and leg motion met the recorder window in 2.65 sim s, but this did not establish a healthy supported hold. The explicit controller restart succeeded, while the standing check and reset failed. Authorization stayed blocked. |

Clock reset and the controller-restart case both require an intentional
simulation relaunch if fresh or standing feedback cannot be recovered.
Confirm disarmed idle with a clear latch in the new session before an
operator grants another lease. The motion supervisor does not automatically
restore the controller or the lease. The experiment harness explicitly
requests the restart only in the controlled controller-loss probe.

The detailed reports include stop onset, standing confirmation when observed,
body speed and joint traces, and latched diagnostics. A pass on command
containment can coexist with a failed physical stop envelope.
