# Phase 9A.2 interactive simulation

The visual demonstration runs in the unchanged realistic playroom. In visual mode the existing Phase 9A disarm flag disables every motion source before supervisor initialization. SLAM and manual mode start without the child. The keyboard accepts one forward pulse through the existing manual lease, TwistStamped topic and cancel/E-stop services. Terminal input lacks key-release events. The client uses bounded pulses, suppresses input repeats between pulses, and relies on the independent supervisor watchdog if the process disappears.

## Baseline and recovery

The local and SSH remote Phase 9A.1 branches pointed to `9f3683655c3287f8c70cf12520062ea434be7266`. The root Catkin profile and last-build profile matched both backup files byte-for-byte. The active root build marker confirms a devel-space, non-install build. The Phase 9A.1 installation remains separate. Explicit Catkin workspace selection resolved the parent and nested dependency workspace correctly. No recovered dependencies were rebuilt. The Phase 9A.2 Catkin installation is under `~/jethexa_vm/phase-9a2-ws/install`. Its runtime environment selects Phase 9A.2 before the recovered dependencies and root manufacturer underlay.

The original realistic-room smoke test reported 19 running controllers, 721 rays at 10 Hz, scan-time TF connectivity, and a 224 × 192 map at 0.05 m/cell. The stationary AMCL test completed with 113 scans and zero reported faults. The first attempt on a new Gazebo port failed because the sandbox prevented creating its directory in `~/.gazebo`. The existing log-directory port allowed the retry. A Phase 9A.1 runner initially reset the source chain and lost `move_base`. With the recovered dependencies retained, isolated following completed its goal test, moved the reference model 64.9 mm, and recorded zero surveyed collision or near-clearance entries. The caregiver contract completed and eSpeak produced a waveform using the existing backed-up binary. Vosk speech recognition and physical audio output were outside this compact check. Prior Phase 3R and 3R.2 fidelity failures and Phase 9A.1 results remain in their original commits.

## Visible scene

A roughly 0.85 m primitive figure and fourteen toy items or groups use static SDF links with visual geometry. The node moves only the visual child's model pose. The child has five waypoints and six undirected edges, default seed 73, speed 0.34 m/s and simulation-time pauses of 0.8–2.0 s. All straight edges remain inside the convex wall inset. A geometry audit at 20 mm sampling reported at least 0.134 m clearance to the surveyed obstacles intersecting its lower portion, using a 0.21 m proxy radius. No furniture intersections were observed in the recorded sequence. Alternate seed and repeat-seed behavior were checked in the route algorithm. The visual scene has no target-observation publisher or link to the following pipeline.

The live run tracked 4.554 m of proxy path across 273 observations over 17.05 simulation seconds. The largest sampled step was 37.4 mm with irregular sampling. The visual pause and resume service passed, the simulation clock stopped when paused, and reset returned the proxy to (0.60, 0.25). Toddler-disabled mode spawned only toys and the original scene models. The actual Gazebo render shows the colored child, toy car, balls, blocks, rings and teddy.

## Stationary maps and resources

| Run | 721-ray scan rate | Real-time factor | Gazebo server CPU / RSS | Gazebo GUI CPU / RSS |
|---|---:|---:|---:|---:|
| SLAM original | 10.00 Hz | 1.005 | 38.0% / 308 MiB | 65.9% / 312 MiB |
| SLAM toys | 10.00 Hz | 1.007 | 36.2% / 309 MiB | 82.4% / 320 MiB |
| Visual child and toys | 10.00 Hz | 0.999 | 38.6% / 308 MiB | 109% / 323 MiB |

CPU is the process-lifetime `ps` snapshot relative to one logical CPU. RSS is a point observation. The visual run had no RViz; original and decorated SLAM ran RViz. Independent SLAM runs differed at 64 of 43,008 saved pixels. Independent starts also shifted some wall-edge laser returns by more than one range bin. The maps therefore cannot establish exact sensor invariance. A paired stationary capture is recorded separately.

## Supervised movement

All three runs used the realistic-room entrance and no new visual objects. They were consecutive pulses within a single start, with verified standing between pulses. The matched historical personal evidence also existed. Four prior 0.02 m/s forward pulses at 0.79 s recorded physical stop times of 0.61–0.72 s and stop paths of 7.0–9.4 mm. A prior 0.09 rad/s turn recorded 1.36 s and 29.7 mm. The fresh results were more variable.

| Forward command | Net forward / lateral | Mean planar speed | Raw odom endpoint | Response | Physical stop | Stop path | Explicit targets |
|---|---:|---:|---:|---:|---:|---:|---|
| 0.02 m/s, 0.79 s | 17.0 / 5.7 mm | 23.0 mm/s | 32 mm | 0.55 s | 1.41 sim / 1.40 wall s | 37.8 mm | Failed both |
| 0.02 m/s, 1.40 s | 21.7 / 5.7 mm | 31.3 mm/s | 32 mm | 0.51 s | 0.82 sim / 0.84 wall s | 14.4 mm | Met |
| 0.03 m/s, 0.79 s | 22.8 / 13.1 mm | 25.0 mm/s | 24 mm | 0.58 s | 1.11 sim / 1.28 wall s | 17.3 mm | Met |

Net displacement is the endpoint of the motion monitor's matched trajectory projected onto the starting robot heading. Mean planar speed describes path velocity during the monitor's measurement window and includes lateral and oscillatory motion. The historical stopping criterion remains 1.3 simulation seconds and 30 mm. The monitor reported eventual stationarity in all runs. Its generic `PASS` label did not mean the stopping limits were met. Aligned final position errors were 16.1, 11.7 and 13.1 mm. Initial and final SLAM maps both contain 43,008 cells with 47 changed cell values. This is a small local map update.

The two candidate settings achieved only modest net forward gains in single consecutive trials. The higher speed more than doubled lateral drift. No new speed, turn, backward, strafe or longer pulse was promoted to the keyboard. The only offered pulse is the previously exercised 0.02 m/s for at most 0.79 simulation seconds. This baseline itself remains unqualified. A latched fault, unavailable feedback, changed authorization, or an absent standing confirmation requires ending operation. Positive motion never resumes automatically after a client fault.

## Limitations

The human-shaped proxy has no walking articulation, realistic behavior, biomechanics or collision response. Its route is randomized only within a small predefined graph. Furniture avoidance is not a runtime feature, and custom routes may visually cross furniture. Toys have no contact physics, and JetHexa can visibly pass through them. Gazebo rendering does not establish behavior of a camera sensor or detection algorithm. No RGB camera topic is included in these demonstrations. LiDAR, camera and collision visibility are distinct, and decorative objects are unsuitable as avoidance or hazard-detection evidence.

A keyboard pulse can be requested only in an isolated SLAM/manual launch with no visual child, and a tap is not a guarantee of physical motion or stopping. The visual mode disarms JetHexa and remains separate from virtual following. Long-duration motion, odometry accuracy, complete room exploration, physical JetHexa validation and safety around children remain unqualified. VM load and input autorepeat can affect timing. Use discrete taps, wait for standing and use the E-stop for urgent cancellation. The watchdog and E-stop revoke authority independently of physical settling.

Future work should prioritize physical-platform characterization, motion qualification and independent perception integration before mixing a moving proxy and gait in any broader demonstration.

## Terminal verification

The PTY tests exercised uppercase W, one-shot expiry, Space cancellation, SIGTERM exit, forced process death, manual authorization timeout, X and rejection after the E-stop latch. Esc exited the client. Speed increase and decrease remained clamped to the single exposed level. S, A, D, Q and E printed their disabled status. The supervisor reported a watchdog timeout after forced process death. None of these observations establishes timely physical stopping.

The first PTY attempt cancelled immediately because the client compared a live feedback sample with a pre-read clock snapshot. Snapshot order was corrected. A retry exposed a feedback issue in the interface: the repeat-input suppression also hid immediate post-E-stop rejections. The final client gives the rejection even in that window. Raw transcripts preserve these attempts.

The saved motion map reopened through the separate map-review launch at 224 × 192 and 0.05 m/cell. This launch starts a static map server and optional RViz in a separate session.

## Paired scan and isolated regression

One disarmed stationary session sampled ten scans in each window before and after spawning and deleting the models. There were no finite/invalid ray transitions relative to the first scan in any window. Among 6,930 finite comparisons per window, changes above 10 mm numbered 160 in the first empty window, 123 in the second empty window, 41 with toys, 175 with child and toys, and 23 after both were removed. Large isolated wall-edge changes also occurred in empty windows. This noisy comparison found no attributable visual-object return. It does not establish exact sensor invariance or costmap behavior in a different sensor setup.

On the completed Phase 9A.2 overlay, the same isolated goal regression completed again, with 61.4 mm reference-model excursion and zero surveyed collisions or near-clearance entries. It also published local caregiver data and generated a synthetic eSpeak response WAV.

The original Phase 9A.1 source branch remains available. Experimental inertia and stance corrections from the Phase 3 repair branches were excluded.
