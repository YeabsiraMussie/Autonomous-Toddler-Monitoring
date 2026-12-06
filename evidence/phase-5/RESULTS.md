# Phase 5 AMCL localization results

The simulation started from Phase 4 commit `2a24ee3`. The environment used Ubuntu 18.04.6, ROS Melodic, Gazebo 9, and a user-space build of Melodic AMCL 1.16.7. VMware Tools periodic time sync was disabled and `systemd-timesyncd` was active. The existing motion supervisor settings remained in place. See the [environment record](environment.txt) and [catkin build](project-build.txt).

The map server loaded both selected Phase 4 rasters at 0.05 m per cell. Both are 224 × 192 cells with raster origin `[-6, -5, 0]`. With raw odometry, AMCL owns `map -> odom`, the existing odometry relay owns `odom -> base_link`, and the robot state publisher connects the laser frame `lidar_visual_link` through `body_link`. The gyro test substitutes only the experimental odometry bridge within its own simulation launch. Gmapping is absent from the localization launch. RViz uses `map` and displays the saved occupancy grid, live scan, robot, particles and pose.

All times in the quantitative tables are simulation seconds except CPU and elapsed wall time. The estimated pose is scored against Gazebo reference odometry at the pose's scan stamp after the fixed map registration. `poses.csv` contains the per-sample estimated and reference poses, covariance, nearest observed particle count, error and timestamped TF check. Movement cases also provide `propagated_tf.csv` at input scan times wherever the TF and reference records bracket the stamp. The compressed JSONL files retain the received messages and supervisor events. The [preregistered criteria](PROTOCOL.md) specify the convergence interval and thresholds. The 0.15 m local gate spans three raster cells, and a 0.15 rad heading error corresponds to roughly 0.15 m lateral projection at 1 m. These bounds suit an isolated planning input check around known starts. Doorway clearance and motion authorization need their own evidence. `complete` describes whether capture completed. The gate and error fields describe localization performance.

Across all planned folders, 27 of 37 attempts completed acquisition. The remaining 10 are retained with the startup or interruption evidence. The simple pilot exercised the full pipeline and is excluded from the main held-out denominators. Its first launch raced ROS master startup, and the immediate retry found the preceding session still listening. In the first held-out batch, seven attempts failed before capture because Zsh launch arguments such as `-.15` arrived as YAML strings. The harness now casts spawn values to floats and those cases were retried with the same numerical inputs. All attempt folders are retained. The first harness version used the Phase 4 reference registration to convert nominal launch coordinates when constructing approximate priors. It had no live truth input to AMCL. The final harness uses the nominal Phase 4 launch datum for this conversion and reserves the measured registration for evaluation. The difference in the prior is under 0.05 mm and 0.000004 rad at the tested starts. The final nominal-datum smoke tests converged in 2.41 sim s in the simple room and 2.32 sim s in the realistic room. The first realistic visual retry exited with signal 15 before the capture closed. Its headless rerun used the same prior. The runner log contains a duplicated output line for the one changed-obstacles case. Treat each unique case folder as one attempt.

## How to reproduce the scoring

From `~/jethexa_vm/src/toddler_sim`:

```zsh
OPENBLAS_NUM_THREADS=1 python3 scripts/evaluate_localization.py evidence/phase-5
```

After sourcing the demo environment and stopping any previous launch, replay
the case manifest against a fresh evidence directory:

```zsh
cases=( "${(@f)$(<config/localization_trials.txt)}" )
scripts/localization_suite.zsh /tmp/phase5-replay "${cases[@]}"
python3 scripts/evaluate_localization.py /tmp/phase5-replay
```

See the [complete numeric summary](summary.json), [captured attempt folders](./) and [demonstration instructions](../../PHASE5_DEMO.md).

## Local initialization and stationary accuracy

| Room | Case | Convergence sim s | Median / worst position m | Median / worst yaw rad | Peak settled drift m / rad | Particles, median | AMCL CPU % | RTF |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| simple | simple-local-1 | 2.3 | 0.015 / 0.018 | 0.006 / 0.033 | 0.015 / 0.01 | 501 | 7.2 | 0.69 |
| simple | simple-local-2 | 2.31 | 0.004 / 0.074 | 0.019 / 0.115 | 0.016 / 0.004 | 501 | 8.6 | 0.68 |
| simple | simple-local-3 | 2.41 | 0.01 / 0.031 | 0.006 / 0.018 | 0.011 / 0.008 | 501 | 6.4 | 0.9 |
| simple | simple-local-4-retry | 2.6 | 0.027 / 0.122 | 0.014 / 0.207 | 0.019 / 0.037 | 501 | 7.6 | 0.9 |
| simple | simple-local-5 | 2.39 | 0.023 / 0.028 | 0.017 / 0.024 | 0.024 / 0.011 | 501 | 6.7 | 0.93 |
| realistic | realistic-local-1-final | 2.63 | 0.005 / 0.035 | 0.008 / 0.038 | 0.012 / 0.006 | 501 | 6.7 | 0.83 |
| realistic | realistic-local-2-final | 2.38 | 0.025 / 0.079 | 0.015 / 0.097 | 0.021 / 0.011 | 501 | 7.7 | 0.75 |
| realistic | realistic-local-3 | 2.37 | 0.012 / 0.029 | 0.011 / 0.045 | 0.005 / 0.019 | 501 | 6.4 | 0.85 |
| realistic | realistic-local-4-final | 2.65 | 0.014 / 0.111 | 0.005 / 0.161 | 0.023 / 0.016 | 501 | 9.0 | 0.63 |
| realistic | realistic-local-5-final | 2.38 | 0.033 / 0.048 | 0.017 / 0.019 | 0.051 / 0.01 | 501 | 7.3 | 0.74 |


## Bounded supervised movement

| Case | Odom | Verified stops / attempted pulses | Within Phase 3 time and path | Direct AMCL samples during commands | Propagated command P95 m / rad | Propagated stop P95 m / rad | AMCL CPU % | RTF |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pilot-live | raw | 4 / 4 | 3 | 2 | 0.052 / 0.048 | 0.053 / 0.047 | 4.5 | 0.43 |
| realistic-gyro-final | gyro | 4 / 4 | 4 | 0 | 0.033 / 0.01 | 0.037 / 0.01 | 6.1 | 0.63 |
| realistic-motion-final | raw | 4 / 4 | 3 | 1 | 0.04 / 0.082 | 0.046 / 0.084 | 5.6 | 0.73 |
| realistic-motion-repeat | raw | 4 / 4 | 4 | 2 | 0.044 / 0.061 | 0.045 / 0.058 | 5.2 | 0.83 |
| simple-motion | raw | 4 / 4 | 4 | 2 | 0.048 / 0.055 | 0.049 / 0.054 | 5.7 | 0.81 |
| simple-motion-repeat | raw | 4 / 4 | 4 | 3 | 0.039 / 0.069 | 0.041 / 0.063 | 5.1 | 0.87 |


## Global localization and stationary recovery

| Case | Convergence sim s | Median position m | Median yaw rad | Convergence after restoring nominal seed, sim s | Median particles | AMCL CPU % | RTF |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| realistic-changed | 2.4 | 0.016 | 0.005 | — | 501 | 6.7 | 0.77 |
| realistic-global | 4.78 | 0.141 | 0.058 | — | 501 | 11.6 | 0.77 |
| realistic-mask | 2.3 | 0.018 | 0.003 | — | 501 | 6.8 | 0.77 |
| realistic-reseed | — | 1.115 | 1.231 | 2.38 | 501 | 6.3 | 0.89 |
| realistic-wrong | — | 1.067 | 1.604 | — | 501 | 6.7 | 0.68 |
| simple-global | — | 0.356 | 0.063 | — | 501 | 11.5 | 0.63 |
| simple-reseed | — | 0.809 | 1.533 | 2.4 | 501 | 7.8 | 0.7 |
| simple-wrong | — | 0.77 | 1.57 | — | 501 | 7.3 | 0.72 |

### Stationary findings

All five local starts per room reached the position and yaw gate. The simple-room median time was 2.39 sim s, with a range of 2.30–2.60. The realistic-room median was 2.38 sim s, with a range of 2.37–2.65. Across the per-start medians in each room, the typical forced-window position error was 15 mm in the simple room and 14 mm in the realistic room. The corresponding yaw errors were 0.014 and 0.011 rad. Worst single forced-window observations reached 0.122 m and 0.207 rad in the simple room, and 0.111 m and 0.161 rad in the realistic room. They occurred before sustained convergence. The largest post-convergence pose change was 24 mm and 0.037 rad in the simple room, and 51 mm and 0.019 rad in the realistic room.

Each local start yielded one scored estimate during the passive first second and 27 after stationary scan updates were requested. First scored estimate latency was at most 0.11 sim s from initialization. The convergence result requires fresh successive estimates, so the passive windows alone cannot establish convergence. The scan-time TF chain resolved for all 280 scored local-trial poses. Median particle count per local trial in the forced window was 501. Estimated covariance varied by run and is recorded with the pose samples. The simple local runs used 6.4–8.6% of one CPU core for AMCL with real-time factors 0.68–0.93. Realistic local runs used 6.4–9.0% with real-time factors 0.63–0.85.

### Robustness findings

The global initialization test passed once in the realistic room and failed once in the simple room. The latter still had median error 0.356 m after forced updates. The global result is sensitive to the room and initial hypothesis distribution. With an intentionally misplaced, tightly constrained local seed, neither room passed. Median position and yaw error were 0.770 m and 1.570 rad in the simple room, and 1.067 m and 1.604 rad in the realistic room. Those observations support checking pose plausibility independently of estimated covariance.

The realistic room converged with a local prior when the diagnostic relay suppressed up to 181 of 721 rays in the forward 90° sector and when all six existing scene props were added in an independent run. Those tests represent fixed sensor dropout and one scene change at the tested start. They leave moving occlusion, more severe obstruction, analogous corridors, longer routes and Gazebo relocation untested.

Compared with the standard realistic-room start, 24 ray indices shifted by more than 0.10 m after props were added. This compares per-ray median ranges over 2.5–7.5 sim s after initialization at the same nominal start. The standard-room repeat had zero indices above that difference. There were no changes in whether the median ray had a valid return. The furniture comparison therefore includes measurable return changes at that position.

### Raw versus gyro-assisted odometry

The matched realistic gyro run reached verified standing after all four pulses. For scan-time TF propagation, command-window P95 position and yaw errors were 0.033 m and 0.010 rad, compared with 0.040 m and 0.082 rad on the matched raw run. The gyro case had no fresh direct AMCL pose during the command windows, so it did not establish direct moving-pose performance. The AMCL process used 6.1% of a core plus 9.9% for the gyro bridge. Real-time factor was 0.63 for gyro and 0.73 for the matched raw run. This is one gyro run with a simulated IMU and short motions. Raw remains the default.

Two follow-up tests repeated the wrong-prior phase and then explicitly applied a correct approximate seed. The wrong phases again missed the gate. Restoring the local prior recovered both cases while disarmed, in 2.40 sim s in the simple room and 2.38 sim s in the realistic room. These were manual-equivalent resets, with no automatic recovery motion.

### Movement and stopping findings

The four raw-odometry movement cases, two per room, met the pose-error gate on their scored observations. They yielded only one to three direct AMCL poses during command windows per case. The additional scan-indexed evaluation takes each map-to-odom transform at its source scan stamp, then composes it with the odometry transform. Command-window P95 from that reconstruction was 0.039–0.048 m and 0.055–0.082 rad across the four raw cases. Direct scan corrections were sparse during these short pulses, and the intermediate trajectory relied on the underlying odometry. This scope leaves sustained tracking over larger displacements unqualified.

Across the four raw movement cases and the gyro comparison, all 20 pulses reached verified standing and 19 met the earlier 1.3 sim s and 30 mm limits. Median stopping time and path were 0.915 sim s and 13.6 mm. The worst time was 1.31 sim s, during the first realistic raw run's turn. The worst path was 23.0 mm, during the gyro run's backward pulse. The four visual-pilot pulses also reached standing and three met the earlier bounds. No runtime motion fault latched during these cases.

All five headless movement experiments exceeded the provisional 0.50 real-time-factor floor. The visual pilot reached 0.43. The realistic visual stationary run reached 0.69. The AMCL process stayed under the provisional 25%-of-one-core CPU budget, with the global tests reaching about 12%. Main-run measurements include the simulator and runner workload prevailing during each trial.

## Acceptance and readiness

| Requirement | Outcome |
| --- | --- |
| Both saved maps, simulation clock, scan frame and single map TF authority | Pass in captured local runs. The scan-time chain resolved for 280/280 scored local poses. |
| Stationary convergence from approximate local starts | Pass, 5/5 independent starts per room under the local engineering gates. |
| Bounded supervised movement with raw odometry | Pass on the sampled short-pulse pose and standing gates. Four independent runs across the rooms and sparse direct pose updates limit the inference. |
| Earlier Phase 3 stopping targets | Partial. 19/20 main pulses and 3/4 visual-pilot pulses met both limits. The prior locomotion, stopping, fault recovery and odometry limitations remain open. |
| Gyro-assisted motion localization | Exploratory. One matched comparison had lower propagated yaw error and zero fresh direct poses during command windows. |
| Stationary global localization and wrong-prior recovery | Global pass in one of two trials. Wrong priors persisted in both rooms. Explicit correct reseeding recovered both rooms in separate follow-up trials. |
| Scan dropout and changed props | Pass on the one local trial of each condition. More varied occlusion and start states remain untested. |
| Runtime budget | Headless movement and local stationary runs met the budget. One visual timing run fell below the real-time-factor floor. |

Proceed to isolated Phase 6 path-planning development using the saved maps and known initialized poses, with movement outputs disconnected. The current evidence supports comparing planned paths under controlled initial conditions. Reliable long-range localization, recovery without a trusted local prior, autonomous movement and deployment still require qualification.

## Evidence index

- [Simple-room RViz screenshot](pilot-live/live-rviz.png) and [realistic-room RViz screenshot](realistic-visual/live-rviz.png)
- [Simple-room position](simple-local.position_error_m.svg) and [yaw](simple-local.yaw_error_rad.svg) graphs
- [Realistic-room position](realistic-local.position_error_m.svg) and [yaw](realistic-local.yaw_error_rad.svg) graphs
- [Supervised movement position](motion.position_error_m.svg) and [yaw](motion.yaw_error_rad.svg) graphs
- [Simple-room robustness](simple-robustness.position_error_m.svg) and [realistic-room robustness](realistic-robustness.position_error_m.svg) graphs
- [Example raw scored poses](realistic-motion-final/poses.csv), [propagated TF track](realistic-motion-final/propagated_tf.csv) and [full compressed capture](realistic-motion-final/capture.jsonl.gz)
