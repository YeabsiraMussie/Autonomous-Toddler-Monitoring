# Phase 4 mapping evidence

This is simulation-only validation from `phase-4-slam`, based on Phase 3
checkpoint `88a64cc`. Phase 3 remains open. The mapping runner sends four
separately authorized 0.79 sim s pulses, in the order forward, positive
yaw, left, backward. The translation commands are 0.02 m/s and the yaw
command is 0.09 rad/s. Each pulse must confirm stationarity and disarmed
idle before the next is attempted. It aborts on a supervisor fault or
unconfirmed hold. This procedure tests a short local mapping view.
It does not explore the room or cross the doorway.

## Launch and dependency record

Gazebo 9, Ubuntu 18.04.6, ROS Melodic and map_server 1.16.7 were used.
VMware periodic sync remained disabled and systemd-timesyncd remained
active. Gmapping 1.4.2 and OpenSLAM Gmapping 0.2.1 were built from
the recorded upstream revisions in a local overlay without sudo.
The installed Melodic native Python TF binding is Python 2. The
project's Python 3 diagnostic bridge publishes the generated TF
message directly to avoid importing that extension.
[Environment](environment.txt) · [Revisions](upstream-revisions.txt) ·
[Melodic Gmapping release](https://index.ros.org/r/slam_gmapping/)

## Map comparison

Cells are 0.05 m. The known-fraction column refers to the registered
5 m × 4 m interior footprint, not the full raster. Peak trajectory
error compares the map-frame robot pose to Gazebo pose after one
initial timestamp-aligned rigid registration. Scan-plane scoring traces
rays through the room's box collisions at the recorded height plus
the fixed mount offset. It tests whether the predicted visible hit
lies within 0.12 m of an occupied cell. It does not count repeated
rays as independently sampled surfaces or include unobservable
back faces. The collision reference is analytical, not a SLAM map.

| World / input / attempt | Interior known | Peak trajectory error | Gmapping CPU, one core | Observed RTF |
| --- | ---: | ---: | ---: | ---: |
| Simple raw 2 | 74.7% | 25.7 mm | — | 0.71 |
| Simple raw 4 | 74.9% | 20.2 mm | 63.2% | 0.86 |
| Simple gyro 2 | 74.7% | 22.0 mm | 58.5% | 0.89 |
| Simple truth 2 | 75.0% | 4.0 mm | 63.4% | 0.88 |
| Realistic raw 1 | 85.6% | 10.5 mm | 44.0% | 0.52 |
| Realistic raw 2 | 85.6% | 20.9 mm | 50.7% | 0.75 |
| Realistic gyro 1 | 85.6% | 17.9 mm | 55.3% | 0.76 |
| Realistic truth 1 | 85.9% | 3.3 mm | 60.5% | 0.89 |

CPU is the Gmapping process's CPU time divided by elapsed wall time
during the movement and stop windows. It excludes Gazebo and RViz CPU.
RTF is simulated seconds per wall second over the same window.
Simple raw 2 ran the client in a separate process namespace and did
not yield a CPU sample. Simple raw 2 and realistic raw 1 had live RViz.
The data do not isolate the effect of the odometry mode on CPU or RTF.

All eight runs had a 10 Hz median scan rate and 3–5 map publications
within pulse-and-settling windows. Unique grid content counts were 5–6.
The recorded authority check found a sole publisher for each odometry
and SLAM TF edge. Raw repeats agreed on 100% of simple and 99.9% of
realistic occupied points using bidirectional nearest agreement within
0.12 m. All completed room width and height estimates were consistent
with 5.00 m × 4.00 m at the 0.05 m cell scale. These rounded estimates
do not establish sub-cell accuracy. Gyro changed yaw input but did not
consistently reduce peak planar error. Diagnostic truth recorded the
smallest peak error while using the simulator's pose as SLAM input.
That result supplies a simulation reference, not deployable SLAM evidence.

### Visibility and oscillation

The simple room showed the walls and exposed obstacle edges. The
realistic traces matched about 97.1% of projected visible wall rays
at the chosen tolerance and at least 99.9% of visible obstacle rays
when rounded to one decimal percent. The realistic raw reference shows
the sofa seat, cabinet and shelving at scan height. The west wall had
the most incomplete visible match. Furniture silhouettes are
occlusions, and some objects above or below the scan plane are absent.
The detector records non-return rays as well as occupied matches. This
short test does not establish clearance behind furniture.

The nine doorway samples were all unknown in the simple room. In the
realistic room, only one to three were free and six to eight remained
unknown across completed runs. The aperture is useful as a map feature.
It is not a traversability result. Maximum absolute measured roll or
pitch varied from approximately 0.014 to 0.022 rad across the completed
runs. Oscillation and receipt-time skew can affect scan registration.
The small courses and matched configuration do not isolate that effect.

### Aborted runs and motion safety

- `simple-raw-1` failed before runtime because an inline launch expression
  was incompatible with Melodic's substitution parser. A separate boolean
  arg resolved it.
- `simple-gyro-1` and `simple-truth-1` failed before movement because the
  bridge imported the Melodic Python 2 TF extension from Python 3. The
  generated-message bridge was validated in the independent retries.
- `simple-raw-3` produced a static map but timed out waiting for startup
  standing. It retains `aborted.pgm` and its capture. No movement was
  granted. A retry allowed more observer wall time without changing
  supervisor thresholds.

The eight completed runs confirmed stationarity for all 32 pulses.
Only 29 met both earlier Phase 3 provisional limits of 1.30 sim s and
30 mm. The worst observed time and path were 1.43 sim s and 40.7 mm.
Maximum per-pulse translation was 34.3 mm. This is a small-view
measurement and does not resolve Phase 3 stopping, fault recovery
or operational odometry limitations.

## Evidence files

- [Comparison](comparison.json) and [TF authority check](authority-check.txt).
- [Simple live RViz](simple-raw-2/live-rviz.png) and
  [realistic live RViz](realistic-raw-1/live-rviz.png).
- [Simple raw saved map](simple-raw-2/final.yaml) and
  [realistic raw saved map](realistic-raw-1/final.yaml), with PGM files
  in the same directories. Other successful runs contain their own maps.
- [Standalone map reopen](map-review-final-metadata.txt) verified a
  224 × 192 map at 0.05 m resolution and 6,063 known cells.
- Capture folders contain the original compressed messages, scan-paired
  trajectory CSVs, visible-surface CSVs, error graphs and launch logs.
  The raw 2 manual launch and first parser failure are included alongside
  the automated manifest.

**Phase 5 recommendation.** Proceed with localization development in
simulation using the saved raw-odometry maps. Start with stationary
initialization, known-pose error and bounded supervised relocalization
checks. Qualify doorway viewpoints and a more varied route separately.
Autonomous navigation and physical deployment remain unqualified.
