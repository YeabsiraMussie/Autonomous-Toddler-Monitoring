# Phase 2R acceptance report

## Scope and provenance

The approved design is commit `3713e47`. The editable project has SHA-256
`a1097ded71cd234733029c7109b245fdbcc526ea534ad3c336cf9aeae5a37d54`,
which matches that commit. Implementation commit `35380ae` is on
`phase-2r-realistic-playroom` in `/home/hiwonder/jethexa_vm/phase-2r`.
The basic-room launch and world, vendor components, supervisor, motion
configuration, gait, TF, LiDAR and odometry files were reused. The
separate Phase 3 working tree stayed on `master`.

| Deliverable | File |
| --- | --- |
| Editable home | [toddler_playroom.sh3d](../../design/phase-2r/toddler_playroom.sh3d) |
| Wavefront source export | [OBJ](../../design/phase-2r/export/toddler_playroom.obj), [MTL](../../design/phase-2r/export/toddler_playroom.mtl), [oak texture](../../design/phase-2r/export/toddler_playroom_room_29.png) |
| Gazebo visual and collision | [COLLADA mesh](../../models/realistic_playroom/meshes/playroom.dae), [static collision model](../../models/realistic_playroom/model.sdf) |
| World and variants | [World](../../worlds/realistic_playroom.world), [launch](../../launch/realistic_playroom.launch), [hazard assets](../../models/hazards/) |
| Reproduction and credits | [ROS setup and launch commands](../../README.md#phase-2r-realistic-playroom), [design](../../design/phase-2r/ROOM_DESIGN.md), [asset licenses](../../design/phase-2r/ASSET_LICENSES.md) |

The 5 × 4 × 2.5 m interior uses local resources. The source export and
converted mesh have 27,012 triangles. The largest texture is 512 × 512.
Checks on exported triangles confirmed a clear doorway center ray, a
jamb return next to it, the adjacent south wall and floor at world Z = 0.
The window panes and surrounding wall are separate components. The
exported door frame has 0.915 m of clear width and about 2.07 m of clear
height. The Gazebo floor extends immediately outside that opening on a
level apron. See the [export verification output](export-validation.txt).

The standard room keeps a central clear rectangle about 2.2 × 1.88 m
between the perimeter furniture and rug-edge ball. The 0.29 m gap
behind the activity table and gaps among the table and chairs remain
outside the proposed JetHexa through routes. The static collision model
keeps the open floor below the table and gaps among the chair legs.
The cubby cabinet and similar low storage use rectangular proxies.

## Comparative GUI performance

The VM ran Ubuntu 18.04.6, ROS Melodic, Gazebo Classic 9.0.0,
four vCPUs and 7.7 GiB RAM. Gazebo reported Mesa llvmpipe.
An installed catkin overlay extended the existing JetHexa workspace.
The comparison ran basic, realistic, realistic, basic in sequence,
with an identical initial robot pose, camera pose, 686 × 782 viewport,
LiDAR, supervisor, 10 ms ODE step and 100 updates/s. RViz was closed
during this comparison. Each settled measurement window lasted
approximately 22 wall seconds. Startup was measured from invoking
roslaunch to observing all 19 running controllers, body feedback,
scan and both odometry streams.

Each scene retained its shipped graphics settings. The realistic scene
disables shadows and the grid. The comparison measures the usable default
configurations and does not isolate rendering cost per triangle. Earlier
realistic runs had the same triangle/material counts and collision geometry
as the final export. A subsequent visual check uses the revised one-sided
bunting orientation.

| Run | Startup (s) | Real-time factor | GUI FPS | Scan Hz sim / wall | Server / client CPU (%) | Server / client RSS (MiB) | Host CPU (%) | Host RAM used (MiB) |
| --- | ---: | ---: | ---: | --- | --- | --- | ---: | ---: |
| Basic 1 | 4.46 | 0.999 | 28.25 | 10.00 / 10.00 | 33.4 / 169.9 | 304.7 / 347.4 | 67.6 | 3,365 |
| Basic 2 | 4.16 | 0.949 | 26.04 | 10.00 / 9.52 | 32.2 / 152.6 | 304.8 / 347.1 | 61.5 | 3,365 |
| Realistic 1 | 4.19 | 0.999 | 52.15 | 10.00 / 9.99 | 32.5 / 108.6 | 308.6 / 298.0 | 53.9 | 3,319 |
| Realistic 2 | 3.70 | 1.000 | 48.10 | 10.00 / 10.00 | 30.6 / 100.2 | 308.5 / 298.2 | 52.2 | 3,342 |

CPU percentages for each process are relative to one logical CPU. Host
CPU is the fraction across all four. RSS and host memory are the medians
of half-second polling. GUI FPS is the Gazebo post-render event count
divided by wall time inside the sample window. Both realistic runs met
the **0.8 real-time factor** and **20 GUI FPS** targets at the tested
viewport. The sample size and software-rendering setup do not establish
a frame-rate guarantee at larger resolutions.

Raw results, per-run resource samples and frame logs are in
[benchmark](benchmark/). [Comparison CSV](benchmark/comparison.csv).
The [test runner](run_validation.bash) can repeat the benchmark or
validation after sourcing the isolated environment in the README.
It uses Gazebo development headers for GUI measurement, plus Python 3,
NumPy and SciPy for the offline mesh checks.

```zsh
cd ~/jethexa_vm/phase-2r
bash evidence/phase-2r/run_validation.bash benchmark /tmp/phase2r-benchmark-repeat
bash evidence/phase-2r/run_validation.bash validate /tmp/phase2r-validation-repeat
```

## Stationary stability

The standard room ran headless for 300.37 wall seconds after settling.
The Gazebo clock advanced 287.74 seconds (RTF 0.958). The probe accepted
28,772 robot body samples. The settled body position varied by 0.24 mm in
X and 0.58 mm in Y. The room model remained at its origin, and the observed
scan cadence was 9.999 Hz simulation time and 9.58 Hz wall time.
The [stationary data](runtime/stability/runtime.json) records the body,
scans, frames and controller readiness for this run.

## Runtime acceptance

| Check | Observed result |
| --- | --- |
| Catkin and world load | Installed overlay build succeeded. Gazebo Classic loaded the final world through the normal headless and `gui:=true` launch paths. The local SDF checks passed for the room and all six props. [Build](runtime/final-gates/catkin.log) · [SDF](runtime/final-gates/sdf.log) · [GUI probe](runtime/final-gates/normal-gui.json) |
| Standard and hazard variants | Gazebo reported only the base room and robot in standard mode, all six additional model IDs in the hazard preset, and only `fallen_chair` in the selective run. [Standard](runtime/standard/runtime.json) · [Preset](runtime/hazard-all/runtime.json) · [Selective](runtime/hazard-selective/runtime.json) |
| Spawn and standing | The default spawn settled with all 18 position controllers and the joint-state controller running. A 5-minute observation and the post-cancel holds verified stable floor contact at the tested poses. [Stationary data](runtime/stability/runtime.json) |
| Compound and floor collisions | The 20 mm-radius ODE test sphere settled at world Z = 0.520 m on the table. It settled at 0.020 m below the table and at 0.020 m through the visual-only rug. [Contact probe](runtime/standard/contacts.json) |
| Basic-room regression | The original world loaded with its eight environment models and JetHexa, returned 672 finite LiDAR beams in the sample, and operated with the same TF and controllers. Fresh headless forward motion and cancellation both completed. [Basic room probe](runtime/simple-regression/runtime.json) · [Motion](runtime/simple-forward/attempt-1.json) |
| Realistic-room supervised motion | A fresh 1.4 s forward command moved the robot and produced a confirmed stable stop. The combined translation-and-yaw trial returned to idle after cancellation. [Forward](runtime/realistic-forward/attempt-1.json) · [Combined](runtime/realistic-combined/attempt-1.json) |

The successful forward trial stopped 0.81 simulation seconds after the
stop request and traversed 10.6 mm during the stop interval. The basic
room's successful run stopped after 0.54 simulation seconds and 4.5 mm.
These are individual observations. Delayed commands in earlier runs on
both rooms encountered the existing feedback-health latch and were
rejected before motion. An RViz session was active during the first
realistic-room attempt. The successful retries used fresh headless
launches. Qualification with concurrent GUI load remains open.
[Realistic initial attempt](runtime/standard/forward.jsonl.gz) ·
[Basic initial attempt](runtime/simple-regression/forward.jsonl.gz) ·
[Rechecks](runtime/headless-rechecks.log)

The combined trial measured the actual poses of the 18 coxa, femur and
tibia collision links. The probe transformed the extrema of the vendor
STL collision hulls using each link pose and the URDF collision transform.
Its sampled planar hull envelope was **0.392 × 0.443 m**, with a peak
radius of **0.256 m**. The doorway trials used the same full leg meshes.
The lower tip estimate briefly reached about 12 mm below the nominal
slab plane during the sampled gait. The robot remained supported in
the observed holds and the drop probes confirmed the plane at Z = 0.
The 0.70 m planning diameter leaves about 94 mm radial allowance beyond
the combined trial's sampled maximum, with separate checks needed for
tracking and any narrow furniture passage.

## LiDAR, TF and RViz

Gazebo published 721-beam LaserScan messages at approximately 10 Hz in
simulation time with strictly increasing timestamps in the sampled
windows. The TF paths `odom → base_link → body_link → lidar_visual_link`
were connected with one observed publisher per edge.
`/odom/raw` and `/simulation/ground_truth/odom` both published.
RViz displayed the robot and the orange LaserScan returns in `odom`.
This validates publication. The 1.4 s realistic trial still showed about
46 mm of raw-odometry planar error against Gazebo ground truth.

The sampled standard and all-hazard scans matched their predicted
collision returns within 25 mm for 693 common beams each. Doorway,
wall, sofa, cubby, bookshelf, basket, plant pot and exposed chair and
table legs were identified in these samples. The all-hazard scan had
14 matching beams on the fallen chair seat. The measured scanner
origin was about **0.163 m above the floor**. From these poses the
standard ball and the low cable, small-object group, scattered toys,
cup and sharp-object proxy had no fitted returns. Pitch, beam angle
and occlusion can change individual returns. These low props require
other sensing for consistent detection.
[Standard scan fit](runtime/realistic-combined/scan-fit.json) ·
[Hazard scan fit](runtime/hazard-all/scan-fit.json) ·
[RViz capture](screenshots/rviz-scan.png)

## Gazebo screenshots

The following images were captured from Gazebo Classic's live user
camera in the final scene. The doorway floor and apron are continuous
at the modeled level.

- [Entrance view](screenshots/gazebo-entrance.png)
- [Storage and sofa](screenshots/gazebo-storage.png)
- [Activity table](screenshots/gazebo-table.png)
- [Open doorway and level apron](screenshots/gazebo-doorway.png)
- [RViz LaserScan](screenshots/rviz-scan.png)

## Doorway trial outcome and remaining limits

The first sustained approach moved the body center from world Y = −1.959 m
to −2.079 m with 223 mm of conservative lateral leg clearance at the jambs.
A separate exit-side start moved the center from −2.139 m to −2.330 m.
Its minimum lateral clearance was 172 mm. After the stop its trailing leg
hull still reached Y = −2.142 m, about 38 mm inside the outermost jamb
plane at −2.180 m. Neither run showed a lateral jamb strike in the
sampled poses. A subsequent single-pass trial received a supervisor
command timeout at 10.37 s simulation time and then a feedback-fault
latch while stopping. It returned to standing idle inside the passage.
A complete uninterrupted traversal with all legs clearing the opening
remains unqualified. The test did not isolate the transport or VM
scheduling cause of that timeout.
[Approach](runtime/doorway/doorway.json) ·
[Exit-side run](runtime/final-gates/late-doorway.json) ·
[Single-pass trace](runtime/crossing/crossing.json)

The [visual spot check](benchmark/visual-spot-check.csv), after the bunting
orientation correction, measured 0.981 RTF and 27.90 GUI FPS at the normal
spawn and same viewport. The final doorway-only apron correction changed
a visual box and left the collision geometry intact. Some ROS/Gazebo
shutdowns required roslaunch's SIGTERM fallback, including the normal
GUI test. Roslaunch returned zero and the test ports were released.
In the later headless rechecks the harness asked the isolated controller
spawner to unload before sending SIGINT, and those launch logs had no
SIGTERM escalation. The existing supervisor and vendor launch lifecycle
remain as supplied. [Final GUI launch log](runtime/final-gates/gui-launch.log) ·
[Headless recheck log](runtime/realistic-forward/launch.log)
