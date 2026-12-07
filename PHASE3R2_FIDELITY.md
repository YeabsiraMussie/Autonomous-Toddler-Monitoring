# Phase 3R.2 fidelity investigation

**Classification C — blocked despite targeted repairs.** The inertia candidate failed before authorization in both playrooms. The standing transition declined to run under the measured boundary conditions. The default robot model, standing behavior, safety limits and raw odometry remain in service. Neither experiment supports autonomous JetHexa motion or Phase 9 integration.

## Recovery and scope

The nine original development branches, Phase 3R branch, recovery branch and annotated tag matched the previously verified GitHub checkpoint before the new worktree was created. Phase 3R.2 is based on `81302359e94fb5ee6a1b5d984529e51c88536fcf`. The Phase 8 recovery ref still resolves to `767c1bc7017b0f63368f2046369b724174de0225`. Work was performed in `~/jethexa_vm/phase-3r2-ws/src/toddler_sim` and built into an independent install space. Manufacturer sources and the original development worktrees were preserved.

## Inertia audit

The expanded model contains 28 links. The [complete inertia table](evidence/phase-3r2/inertia.csv) gives geometry provenance, dimensions, unchanged mass, original inertial pose and tensor, estimated centre and tensor, principal moments, and uncertainty for all 21 inertial links. The seven frames with no inertial elements were preserved. The local description uses STL geometry. No calibrated CAD mass properties were available in the installed description.

The candidate models each collision STL as a uniform solid box within its scaled extents. The centre is the bounding-box midpoint translated and rotated into the link frame. The diagonal principal tensor uses the solid-box formula with the original link mass. The candidate rotates that tensor to link axes at the estimated centre. It writes the inertia origin at that centre with zero RPY and validates positive principal moments and the rigid-body triangle inequalities. Geometry, joints, masses, sensor placement and Gazebo settings remain identical in the model comparison. A collision proxy can contain empty space or omit internal parts, so uncertainty is high even when the tensor is physically realizable. [Model comparison](evidence/phase-3r2/regression/model-diff.txt)

| Example link | Mass kg | Collision box mm | Estimated principal moments kg·m² |
|---|---:|---|---|
| Left front coxa | 0.020 | 68.0 × 44.0 × 44.0 | 6.5e−6, 1.1e−5, 1.1e−5 |
| Left front femur | 0.070 | 100.0 × 50.0 × 44.1 | 2.6e−5, 7.0e−5, 7.3e−5 |
| Left front tibia | 0.110 | 132.8 × 38.0 × 36.4 | 2.5e−5, 1.7e−4, 1.7e−4 |
| Body | 1.000 | 217.9 × 167.2 × 156.9 | 0.0044, 0.0060, 0.0063 |
| LiDAR housing | 0.080 | 80.2 × 88.1 × 43.1 | 5.5e−5, 6.4e−5, 9.5e−5 |
| Depth camera housing | 0.040 | 89.8 × 26.6 × 29.3 | 5.2e−6, 2.9e−5, 3.0e−5 |

The supplier XML sets unit moments for these links. For the 20 g coxa that implies a 7.07 m radius of gyration. The smaller candidate values follow from measured geometry and retained mass, independent of stop outcomes. These are development estimates rather than physical JetHexa identification.

## Controlled experiments

Matched development pulses used the same 0.04 m/s forward request, 0.7 sim s duration, per-world spawn pose, controller gains, gait period, foot lift, floor and supervisor. The longer C trial was a separate 1.4 sim s diagnostic. Each line is an independent launch; no pooled or held-out success rate is implied.

| Trial | Configuration | Result | Stop sim s | Stop wall s | Path mm |
|---|---|---|---:|---:|---:|
| A-real | Realistic stock | Stationarity confirmed | 1.55 | 2.25 | 37.3 |
| A-simple | Simple stock | Stationarity confirmed | 1.26 | 2.42 | 26.3 |
| B-real | Realistic candidate inertia | Nonfinite body/joints at 1.98 sim s, feedback fault | — | — | — |
| B-simple | Simple candidate inertia | Launch rejected during overlay rebuild due to mismatched launch arguments | — | — | — |
| B-simple-retry | Simple candidate inertia | Nonfinite joints at 1.77 sim s and body at 1.80 sim s, feedback fault and manual authorization rejected | — | — | — |
| C-real | Realistic blend requested | Blend refused; stock transition completed | 1.12 | 1.57 | 18.1 |
| C-simple | Simple blend requested | Blend refused; stock transition completed | 1.20 | 2.28 | 21.6 |
| C-long | Realistic longer pulse, blend requested | Blend refused; stock transition completed | 1.05 | 2.53 | 22.9 |

The B trials produced nonfinite feedback before any movement command. The unmodified controller uses high proportional and derivative gains, effort interfaces, and the original 10 ms physics step. The estimated inertias are radically different from the unit tensors. This measures instability of the candidate under the existing controller/contact discretization, without identifying a unique numerical or control mechanism. No PID gain, damping, friction, solver or effort-limit tuning was undertaken. Combining B with a standing blend cannot address its preceding startup fault and was not attempted. [Startup velocity graph](evidence/phase-3r2/startup-speeds.svg) · [Attempt summary](evidence/phase-3r2/summary.json)

## Standing transition

The supervisor’s standing event is used as the receipt-time boundary. Desired commands, stamped joint state, receipt-timed body and contacts, and the command/stop/standing markers are retained together. The audit reports a last pre-standing target and first post-standing target per joint. There can be overlap at this boundary because the 18 native scalar messages and the supervisor status are asynchronous. An active-odometry interval is available as a gait activity proxy. The native generator’s exact per-foot epoch is not exported. Finite-difference joint accelerations are sampled estimates and can amplify timing noise.

The stock controls each had a measured maximum target difference near 0.096 rad across their standing boundary. The realistic stock control took 0.51 sim s to reach the standing request and another 1.05 sim s to reach stationarity. Its front-left femur was the last joint above the speed bound. The simple trial had 0.34 and 0.92 sim s respectively; its middle-right femur was last above the limit. The last-speed ordering and contact counts support separating drain and settling, but do not distinguish a contact-induced oscillation from controller response.

The experimental C path captures the last actuated Cartesian foot targets only in the opt-in mode. After the gait has ended, a healthy explicit cancel may submit a cubic smoothstep over the existing 0.5 s standing transition, through the vendor’s own pose setter. It declines any start with a foot more than 5 mm vertically offset from nominal, holds the existing authorization gate throughout, and falls back to the stock transition when refused or faulted. The longer trial logged approximately 14.9 mm offset on all three feet of one tripod. The synthetic near-level fixture exercised the interpolation endpoints and refusal of raised feet. All real C-tagged tests fell back. Their shorter stops cannot be credited to blending. The real support state is not established by the available kinematic proxy; the 5 mm screening bound is not a support guarantee. [Matched-joint comparison](evidence/phase-3r2/standing-response.svg) · [Stock joint response](evidence/phase-3r2/A-real/joint-response.svg) · [Opt-in fallback response](evidence/phase-3r2/C-real/joint-response.svg) · [Long-run refusal log](evidence/phase-3r2/C-long/launch.txt)

## Compatibility and qualification

| Area | Preserved components and interfaces | Targeted verification | Unfinished scope |
|---|---|---|---|
| Simulation, LiDAR, TF | Stock robot, default worlds, controllers, scan and frames | Isolated catkin build, Gazebo erect stance and bounded stock gait, contact/scan captures and mapping scan/TF reports | Candidate inertia did not qualify |
| Mapping and localization | Gmapping, map_server, AMCL, saved map frames and raw odometry | Stationary Gmapping on the stock model and map-server reopen; Completed stationary AMCL retry with the saved Phase 4 map and raw odometry | No moving-map or moving-AMCL test on a repaired model |
| Navigation | Costmaps, NavFn/DWA, swept footprint, strict validation and diagnostic-only motion | Launch resolution, seven nav-guard tests, reference navigation during integrated following/HRI | Long-route clearance and localization remain unresolved |
| Following | Goal lease, following state, target-loss cancellation and hazard guard | Virtual reference integration with target, hazard, localization and sensor changes | JetHexa gait remains disconnected |
| HRI | eSpeak NG/Vosk adapters, priorities, caregiver publication and independent inhibition | Three queue tests and integrated prerecorded synthetic command, warning and caregiver sequence | Audible output and physical hardware remain unqualified |

The explicit stop limit of 1.3 sim s and 30 mm and watchdog limit of 1.8 sim s and 55 mm remain unchanged, along with the 0.500 s command watchdog, 0.750 s feedback freshness, fault latching and separate reset/reauthorization. The healthy-controller watchdog matrix, five held-out repeats per principal condition, workload qualification, guarded recovery reruns and odometry requalification were not advanced. Neither tested correction produced a suitable repaired configuration. Ground truth remained evaluation-only.

Further primary effort should go to identifying approximate link mass distributions and the joint response under controlled conditions. If reliable CAD and actuator data are unavailable, a separately authorized controlled physical-platform measurement of mass properties and actuator response would be more informative than further stop-driven simulation tuning. No physical connection was made here. A credible subsequent simulator experiment needs a stable controller at the geometry-derived inertial scale and a way to verify support before transitioning all feet. Neither should be inferred from a passing isolated stop.

## Reproduce the stock and candidate development runs

Use the existing isolated install overlay. Keep the known Gazebo ports available. Omit the candidate run when demonstrating normal operation. It is expected to fault before driving and is deliberately kept separate.

```zsh
source ~/jethexa_vm/phase-3r-ws/install/setup.zsh
catkin build -w ~/jethexa_vm/phase-3r2-ws toddler_sim --no-deps -j2 -p1 --no-status
cd ~/jethexa_vm/phase-3r2-ws/src/toddler_sim
fidelity_demo=$(mktemp -d /tmp/jethexa-fidelity.XXXXXX)
TODDLER_SIM_ROS_PORT=18455 TODDLER_SIM_GAZEBO_PORT=15456 scripts/fidelity_run.zsh "$fidelity_demo/A-real" false realistic forward .7
TODDLER_SIM_ROS_PORT=18465 TODDLER_SIM_GAZEBO_PORT=15466 scripts/fidelity_run.zsh "$fidelity_demo/B-real" true realistic forward .7
python3 scripts/fidelity_analyze.py "$fidelity_demo"
```

Run the report generator even after the expected candidate failure. A disposable master is stopped after each run. The stock/default production launches run with the physical model and supervisor policy from the recovery checkpoint.
