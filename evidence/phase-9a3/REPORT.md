# Phase 9A.3 verification

## Test environment

Ubuntu 18.04.6, ROS Melodic, Gazebo Classic 9.0.0 with Ogre 1.9, four virtual
CPUs and approximately 7.7 GiB RAM. GUI tests used the furnished realistic
playroom, decorative toys, JetHexa disarmed, and Gazebo GUI enabled without
RViz. The execution sandbox required the existing per-port Gazebo log
directory on port 15426. ROS used loopback port 19425.

## Acceptance checks

- The isolated Catkin build succeeded. The installed Gazebo mesh loader
  reported eight weighted submeshes and one animation timeline.
- The [baked asset check](baked-asset.json) verified a 0.9005 m bind-pose
  height, 35,370 triangles, 18 joints, and 34 animation segments. The walking
  support ankle changes by less than one micrometre between consecutive
  authored planted samples after applying the matched route displacement.
  The baked flat-shoe sole height varies from approximately 0 to 45 mm.
  This is an offline asset calculation.
- The complete six-edge route passed the 0.325 m clearance check against
  the room boundary and furniture proxies. Two 600-second fixed-step dry
  runs with seed 73 produced the same sequence of 209 state entries.
  Seed 74 produced a different sequence.
- [Pilot outcomes](PILOTS.md) reports the failed loader and GUI attempts,
  changes to the neutral pose, and the initial sustained run.

## Interpretation

The recorded joint links expose evaluated animation bones, not contact
sensors. ROS model and link updates arrive independently and contain
different phase samples near state boundaries. The support ankle runtime
measurement is an approximate displacement between samples. The offline
asset check measures the matched animation and root displacement directly.
These results establish substantial reduction of the geometric proxy's
glide. They cannot establish physical contact or biomechanical accuracy.

Hair cards have a coarse edge under Classic's material limitations.
Motion is stylized and shoulder and knee skin weights can crease. Turning
allows a small visual pivot, and sit/rise shifts the feet to reposition them.
The room camera can cut shoes off near the edge of the view. Playing,
reaching, object interaction, vision recognition and robot following were
outside the implemented demonstration.

See the [implementation notes](../../docs/phase-9a3/IMPLEMENTATION.md),
[asset credits](../../docs/phase-9a3/ASSET_LICENSES.md) and
[beginner launch and rollback instructions](../../docs/phase-9a3/QUICKSTART.md).

## Measured GUI results

| Matched initial 25-second window | Geometric proxy | Animated Mina |
| --- | ---: | ---: |
| Real-time factor from simulation time divided by elapsed wall time | 0.993 | 0.990 |
| Mean Gazebo server CPU, one core = 100% | 40.2% | 41.7% |
| Mean Gazebo client CPU, one core = 100% | 98.2% | 96.2% |
| Mean server resident memory | 313.5 MiB | 329.4 MiB |
| Mean client resident memory | 325.9 MiB | 388.3 MiB |
| GUI FPS displayed on one screenshot, not a run average | 33.58 | 30.17 |

The comparison uses the same room, robot, GUI display and comparable
initial time windows. CPU and RSS are measured with procfs for every
approximately one-second interval. The baseline's initial interval was
subsecond and produced a spurious client CPU value. It is preserved in the
raw CSV and excluded from the reported means. See
[comparison data](comparable-window.json) and the raw
[proxy](simple/resources.csv) and [animated](animated/resources.csv) data.
RSS is per process and can include shared pages.

The earlier animated pilot ran for 300.09 wall seconds and advanced 299.61
simulation seconds. It recorded 24 walking entries, 23 turns and eight full
sit cycles. After adjusting the asset's idle and seated poses, the final
run exercised all six states across 30.10 seconds of wall time and 29.81
seconds of simulation time. The five-minute result applies to the earlier
pose bake. The retuned asset has a shorter measured run.

In the final run, pause froze a moving walking pose while simulation time
advanced. Reset returned it to waypoint 0 and preserved the pause
setting, and resume walked the seeded route. There was zero sampled
horizontal actor drift while seated, idle, turning or transitioning
after a 0.15-second state-boundary exclusion. The seated hip was about
0.083 m above the floor, compared with 0.406 m standing. In 63 pairs of
runtime samples classed as supporting-ankle pairs, estimated drift was
16.5 mm median and 39.8 mm at the 95th percentile. Some visible shoe
movement is possible even with the matched baked path. Ground alignment,
bent knees, arm movement and differentiated poses were inspected in Gazebo
screenshots. See [control evidence](animated/controls.json) and
[measured pose summary](animated/motion-summary.json).

The supervisor denied manual authorization in both visual configurations
and no active motion source was observed. The robot drifted under 0.2 mm
horizontally during the retuned run. The manual regression opened with the
robot and neither toddler model, even when the launch was passed the
animated selector. No robot motion was requested. Research and SLAM launch
configurations were checked by roslaunch node listing only.

### Actual Gazebo captures

- [Original geometric proxy](simple/simple.png)
- [Standing](animated/standing_idle.png)
- [Walking in the furnished room](animated/walking.png)
- [Turning](animated/turning.png)
- [Lowering to the floor](animated/sitting_down.png)
- [Sitting](animated/sitting_idle.png)
- [Rising](animated/standing_up.png)
- [Animated demonstration video](animated-demo.webm). This window-only
  recording was assembled from 88 authentic Gazebo captures at a 4 fps
  playback rate and checked by decoding the WebM. It was recorded separately
  from the comparison. Direct X11 video capture was denied by MIT-SHM in
  the execution sandbox.
