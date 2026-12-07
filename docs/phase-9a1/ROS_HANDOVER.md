# 3. ROS navigation, following and HRI

## Responsibilities and dataflow

```mermaid
flowchart LR
    CV[Teammate perception producer] --> Ingress[Perception contract and synthetic adapter]
    Ingress --> Following[Following state and goal lease]
    Ingress --> Hazard[Synthetic hazard inhibition]
    Hazard --> Following
    Hazard --> Guard[Navigation guard]
    Following --> Planned[NavFn and DWA]
    Following --> Guard
    Planned --> Guard
    Guard --> Ref[Isolated reference motion]
    Following --> HRI[Offline HRI decision]
    Ingress --> HRI
    Hazard --> HRI
    Vosk[Vosk WAV decoder] --> HRI
    HRI --> Espeak[eSpeak NG and playback]
    HRI --> Snapshot[Caregiver event and context]
    Snapshot --> Mock[Mock consumer and receipt]
    Snapshot --> App[Future caregiver application]
    Gazebo[Separate disarmed Gazebo mode] --> Supervisor[Independent standing and fault supervisor]
```

| Node or subsystem | Topics and responsibility |
|---|---|
| `map_server`, `amcl`, Gmapping | `/map`, `/amcl_pose`, scan/TF. Reference uses Phase 4 saved maps and idealized pose rather than AMCL. In Gazebo visualization AMCL owns map-to-odom. Gmapping runs on a separate mapping launch. |
| `move_base` | NavFn/DWA, global and local costmaps, `/move_base/{goal,cancel,result,make_plan}`. Commands go to `/phase6/diagnostic/cmd_vel`. |
| `navigation_guard` | Validates path, costmaps, scan/pose, velocity, hazard and lease. Publishes `/phase6/validation/status` and `/phase6/reference/validated_cmd_vel`. |
| `following` | `/phase7/target`, `/phase7/target_lost`, `/phase7/status` and `/phase7/permit`. Issues and cancels goals. Permits are tied to the current goal and expire independently. |
| `navigation_reference` | Sole execution consumer of the validated velocity in virtual mode. Publishes idealized pose, odometry/TF and synthetic scans. No Gazebo robot exists in this master. |
| `phase9a_adapter` | `/phase9a/perception/{target,health,event,status}`, synthetic CV gates. |
| `hri_asr`, `hri_manager`, `hri_tts` | `/hri/{audio_file,speech,intent,monitoring,request,playback,caregiver}`. Short offline WAV and explicit conversation priorities. No motion-authorization output. |
| `hri_recorder`, `phase9a_console` | Independent local logging and health. Publishes `/phase9a/{status,caregiver}`. Loopback dashboard has synthetic fixture controls only. |
| `jethexa_controller` | Present only in separate simulation visualization for this phase. The disarmed flag removes all authorized sources. Supervisor still monitors standing, watchdog and feedback and retains fault latching. |

The reference tree is `map → odom → base_link` with known synthetic
LiDAR offset. Visualization uses the same public frame names on an
independent master with real simulated scan timestamps. Keep one TF
authority per transform. Keep ROS publishers on one agreed local clock
and require fresh stamped inputs after restarting a producer.

The following path is acquisition, observation, planning, following,
goal completion or cancellation, then reacquisition as needed. Loss or
hazard revokes the goal-specific lease. The guard checks motion
independently of HRI and notification success. A required planner or
synthetic target node exiting terminates the reference launch. Do not
restart only the missing required process on a dying graph. Restart the
whole isolated master and rebuild observations with all old goals and
leases discarded. Component-specific restart results are in the
readiness report.

## Automated interface use

Run the tests from the Phase 9A.1 worktree. The current VM Catkin
workspace extends the verified Phase 9A install overlay. No personal GUI
exercise is required.

```zsh
cd ~/jethexa_vm/phase-9a1-ws
source ~/jethexa_vm/phase-9a-ws/install/setup.zsh
catkin build -w ~/jethexa_vm/phase-9a1-ws toddler_sim --no-deps -j2 -p1 --no-status
cd ~/jethexa_vm/phase-9a1-ws/src/toddler_sim
handover_tests=$(mktemp -d /tmp/phase9a1-contract.XXXXXX)
scripts/phase9a1_check.zsh "$handover_tests/contracts" contract 22425
scripts/phase9a1_check.zsh "$handover_tests/hri-restart" manager 22635
```

Common failures include using the vendor or default ROS master instead of
the reserved loopback fixture, a non-metric ROI treated as a point,
camera/map stamp mismatch, absent or stale health, wrong target ID, and
sending a WAV before playback-aware gating clears. ROS graph presence
does not by itself prove that an audio engine or localization stream is
healthy. A fresh output directory is needed when restarting the console
because it creates its resource log exclusively. Hardware calibration,
resource margin and certified physical motion are outside this phase.

```mermaid
sequenceDiagram
    participant S as Synthetic hazard source
    participant G as Navigation guard
    participant F as Following state machine
    participant N as move_base
    participant H as HRI manager
    participant C as Caregiver consumer
    S->>G: Assert independent inhibition
    S->>F: Assert inhibition
    G->>G: Suppress reference command
    F->>N: Cancel active goal
    F->>G: Stop renewing its goal-specific permit
    S->>H: Report synthetic hazard context
    H->>C: Publish local event and updates
    H->>H: Queue or preempt speech
    C-->>C: Record receipt separately from human acknowledgement
```

The diagram shows independent subscriptions rather than delivery order.
In the CV fixture the adapter publishes the inhibition and the hazard
event on different channels. In virtual scripted tests the existing
synthetic Boolean drives the separate HRI report. Neither path waits
for synthesis, caregiver receipt or human acknowledgement before
inhibiting the virtual command.
