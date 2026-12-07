# Component failure and recovery matrix

The fixture uses a disposable virtual graph and verifies reference
command suppression. No actuator bridge or auto-restart policy was
added. When a source is lost, recover data freshness, health and
localization before accepting new goals. Old goals and leases must not
survive a full stack restart.

| Fault or delayed start | Observed containment | Recovery procedure |
|---|---|---|
| HRI manager terminated with a goal active | The hazard still cancelled that goal. Eleven late command samples were zero during the fault fixture. Restart was delayed while the guard and hazard stayed active. | Controlled component restart with exact private configuration. Wait for the node RPC, topic registration and a fresh event receipt. Leave the active hazard asserted until an explicit valid clear. |
| eSpeak executable unavailable | The synthesis failure was reported. A separate guard still inhibited the hazard while the local caregiver path received it. | Restore the configured binary/data and start a fresh TTS process if its environment changed. Verify synthesis separately. Recovery after fixing the engine package was not exercised here. |
| Vosk model unavailable | A synthetic file produced an engine/input failure while independent hazard containment and caregiver reporting continued. | Restore compatible library/model and verify a fresh decode after health/gating. Restart the adapter if its startup parameters change. Actual model repair/reload on target was not tested. |
| Audio playback device failure | Prior Phase 9A forced invalid ALSA playback while the hazard guard remained effective. | Select a verified device or use the file-only test mode. Physical playback remains an audio hardware check. |
| Local caregiver recorder stopped | The HRI publication and console receipt remained observable. The guard still inhibited the injected hazard. | No movement-system intervention. Start a new recorder with a fresh output directory to restore that local log. App receipt and human acknowledgement are separate. |
| Synthetic target stream paused | Target loss cancelled the active goal; six late samples were zero. Valid publication resumed with fresh acquisition. | Restore healthy fresh input. A new goal must be built from reacquired data. No process restart needed for a transient stream pause. |
| Required synthetic publisher killed | roslaunch shut down the reference graph. The retry observed reference RPC disappearance after about 17.58 s. Eleven late samples were zero. | Full isolated master restart. Recreate the synthetic source and perception state. |
| Required planner killed | roslaunch shut down the reference graph. On retry the reference RPC disappeared after about 0.83 s; five late samples were zero. | Full isolated master restart with no restored goal or permit. |
| Localization input invalid or lost | Reference localization-loss tests use an invalid pose, followed by fresh data. An active goal cancelled in about 43 ms, and 22 late command samples were zero. | Restore fresh, correctly framed localization. AMCL reseeding, if needed in visualization, requires operator verification. |
| LiDAR feed lost | Existing scan-freshness and goal cancellation paths remain active. The synthetic scan-loss test cancelled an active goal in about 393 ms, and 14 late command samples were zero. | Restore fresh scans and costmap state. Wait for a new valid lease. No audio dependency. |
| Dashboard/console terminated | Hardware authority remained disabled. The active goal was cancelled through the independent hazard path; ten late samples were zero. | Controlled console restart with new output directory and available HTTP port. The original recorder protects local event traces while console snapshots are absent. |
| Delayed HRI cold startup and registration | With HRI absent, a hazard cancelled an active virtual goal and 12 late command samples were zero. Launching HRI later restored a fresh caregiver event. In the separate restart fixture, the HRI process endpoint became reachable before its subscribers connected. | Keep the guard and existing hazard independently active. Wait for topic readiness and receipts after starting HRI. Peer-side automatic restart and arbitrary startup ordering remain unqualified. |

Early restart and shutdown attempts remain archived. The first manager
and dashboard probes hit a Melodic client RPC-type mismatch. A second
manager attempt published at process reachability before topic
registration. The first required-node probes timed out waiting for
master registration changes, even though roslaunch initiated shutdown.
The final checks use live endpoint reachability and preserve no-command
evidence separately. The larger required-publisher shutdown time is a
process termination observation and is separate from the command guard's
latency. Each retry is a development result.

Direct human action is required for intentional hazard reset, fault
review, and any physical experiment. A caregiver receipt/ack is never a
clear signal.

[Raw fault attempts](../../evidence/phase-9a1/attempts.csv) ·
[Phase 9A baseline](../../PHASE9A_REPORT.md)

The [full-interval command replay](../../evidence/phase-9a1/restart-command-check.csv)
also checks the period after components return. There were zero nonzero
commands among 341, 395 and 252 late samples for the manager restart,
dashboard restart and delayed HRI startup, respectively. Each capture
kept the synthetic hazard asserted until its disposable launch shut down.
