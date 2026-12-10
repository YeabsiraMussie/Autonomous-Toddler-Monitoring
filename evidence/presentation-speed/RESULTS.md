# Presentation performance and heading evidence

## Interpretation

The original timing contains 30 seconds of holds in a 47 simulation-second sequence. On its two moving segments the visual proxy covers 0.43966 and 0.40792 m in 9 and 8 simulation seconds respectively. This gives 0.0489 and 0.0510 m/s. The selected preset retains the same route, with eased segments lasting 3 and 2.667 simulation seconds. Segment means rise to 0.1466 and 0.1530 m/s. Easing makes instantaneous speed nonuniform and gives zero endpoint velocity. This speed only applies to the geometric toddler.

The original worlds, assets, 10 ms physics step and nominal 100 Hz physics update configuration are unchanged. Scene shadows were already disabled. The branch retains AMCL, LiDAR, robot state, both costmaps and the diagnostic navigation guard; local costmap display is off by default. The performance profile caps RViz at 10 FPS (previously 15) and updates presentation markers/state at no more than about eight times per simulation second during playback, plus service-triggered state changes. Idle presentation publications are latched while the proxy stays still. The prior node republished markers/state on its 20 Hz wall loop.

## Short repeatable instrumentation

Each baseline mode below is an eight-wall-second, idle, fully initialized sample of the original launch. RTF is the change of actual /clock over monotonic wall time. CPU is percent of one logical CPU; RSS is MiB. RViz-only retains gzserver, AMCL and move_base. The capture-load row ran X11 capture, 960 × 540 conversion, VP8 encoding and a sink instead of writing a movie. The first exploratory script accidentally sampled ROS wall time before the time parameter was set. Those RTF values were discarded. The reported probes subscribe directly to /clock.

| Mode | RTF | gzserver CPU / RSS | gzclient CPU / RSS | RViz CPU / RSS |
|---|---:|---:|---:|---:|
| Original, Gazebo UI only | 0.998 | 44.6% / 310.5 | 109.9% / 324.7 | — |
| Original, RViz UI only | 0.996 | 43.8% / 310.0 | — | 54.3% / 196.6 |
| Original, both idle | 0.835 | 51.4% / 310.0 | 63.8% / 324.3 | 56.8% / 194.2 |
| Original, both + capture-load sample | 0.928 | 44.9% / 310.3 | 70.4% / 325.7 | 53.8% / 196.1 |
| Improved, both idle | 0.863 | 46.1% / 310.1 | 70.4% / 324.5 | 36.8% / 196.4 |
| Improved, active + both | 0.955 | 41.9% / 310.1 | 75.4% / 324.7 | 34.0% / 198.3 |

The improved capture-load sample measured RTF 0.951 over eight seconds, with successful encoder exit. The capture probe ran in a separate process namespace during that sample and could not read the three frontend/backend process counters. Short windows vary enough that the higher RTF in the original capture row does not establish a positive capture effect. They support concurrent frontend load as one contributor. The 4-vCPU VMware guest reports SVGA II; an archived OGRE startup from this VM reports llvmpipe software rendering. Direct comparable Gazebo GUI FPS, GPU counters, and controller per-update latency were unavailable. Neither the physics update setting nor the RViz FPS cap is a measured rendering frame rate. Original controller gait period was 0.8 simulation s.

## Turning decision

A prior manually supervised 0.09 rad/s command for 0.79 simulation s required 0.58 simulation s for observed response and 1.36 simulation s for physical stopping, beyond the 1.30 s criterion. Stopping path was 29.7 mm. First-to-last sampled yaw changed about 0.0205 rad (1.17°) in Gazebo while nominal odometry changed 0.144 rad. The prior report records the whole capture and the final yaw discrepancy. These values are historical and were not pooled with the presentation trials. Neither the unchanged 0.18 rad/s command bound nor lengthening the turn demonstrates qualification.

The updated node only sends Gazebo model states to the geometric toddler. The separate, labelled purple outline is a projected RViz heading reference with a 0.24 rad/s illustration-only rate. Its angular excursion is verified separately from actual JetHexa drift. Manual and navigation authorization attempts are denied. Candidate paths come from the existing NavFn service and are swept against the static map and global costmap before display. Neither turning nor forward gait is exercised.

## Complete rehearsals

Three default split-screen cycles shared one initialized Gazebo/RViz graph. Reset and repeat were verified, and the first cycle included a pause/resume and an example paired-window capture. An eight-second capture/encode probe ran during a later cycle. Gazebo child trajectory samples summed to 0.84758 m on every run; the largest interval between sampled child positions was 21.75 mm. This also includes sampling jitter. AMCL owned map-to-odom; the live global and local costmaps were in map and odom. Both validated candidate routes were present in each cycle. They contained 31 and 26 poses; NavFn service latency was 3.6–16.5 ms over six requests.

| Cycle | Simulation seconds | Wall seconds | Effective RTF | Illustrative yaw excursion | Actual maximum JetHexa yaw drift |
|---|---:|---:|---:|---:|---:|
| 1 | 28.0 | 30.56 | 0.916 | 16.46° | 0.045° |
| 2 | 28.0 | 29.42 | 0.952 | 16.33° | 0.034° |
| 3 | 28.0 | 29.42 | 0.952 | 16.33° | 0.036° |

The original uninterrupted 47 s cycles lasted 55.11 and 55.22 wall seconds (both approximately 0.85 RTF) in the archived rehearsal. The new median is 29.42 wall seconds and 0.952 RTF. These are separate VM sessions; the larger wall-time improvement comes from reducing the script duration and increasing visual proxy speed. The new recording can retain the five-second lead-in and a few seconds of final still view and still fit 35–45 seconds under the measured conditions. The example is a composition of authentic Gazebo and RViz viewports from the same run, with desktop chrome cropped.

Both slower presets also passed one complete headless rehearsal with the original path and both plans accepted. Fast ran 28 simulation seconds in 29.16 wall seconds and normal ran 29 simulation seconds in 30.07 wall seconds. Their mean moving speeds were respectively 0.0977–0.1020 m/s and 0.0489–0.0510 m/s. Headless timing is not a split-screen performance comparison. The fastest tested preset was selected for the recording.

No Gazebo, RViz, Ubuntu or ROS packages were changed. The original presentation checkpoint and the earlier Phase 9A.2 and 9A.3 worktrees were retained.
