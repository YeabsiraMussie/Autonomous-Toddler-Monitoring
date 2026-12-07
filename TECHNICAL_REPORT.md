# Technical report

## Phase 2R timekeeping and supervisor diagnostics

Gazebo Classic's world pacing depends on the guest realtime clock. Repeated
VM clock corrections interrupted physics and feedback long enough to trip
the monotonic supervisor watchdog. Ubuntu time sync remains enabled and
VMware Tools periodic synchronization was disabled. See the [timekeeping
report](evidence/timekeeping/REPORT.md) for before/after evidence and rollback.

The supervisor evaluates the same health and posture gates. It now retains a
fault snapshot with the first failed check, observed ages, thresholds, and last
rejections. Authorization denials include current reasons and any latched
snapshot. The changes are on Phase 2R for validation against the shared Phase 3
baseline, in a source-only commit that can be reviewed separately.

## Phase 2R environment design

The Stage A and B results are recorded in the [room design review](design/phase-2r/ROOM_DESIGN.md).
Sweet Home 3D 7.5 successfully saved and reopened the room on Ubuntu 18.04
using its bundled Java. The design review includes two software-rendered interior
views and an offline sampling of the installed gait's foot-center envelope.
The approved home was exported using Sweet Home 3D's Java3D object factory
and OBJ writer. An indexed COLLADA asset preserves the export's placements,
UVs, colors and geometry in Gazebo metres with Z up. Static collision
primitives model the floor, doorway, separate wall sections and furniture
supports. The ROS launch reuses the same supervisor, controllers, LiDAR,
odometry and TF configuration as the basic playroom. See the
[Phase 2R acceptance report](evidence/phase-2r/ACCEPTANCE.md) for the measured
results and limitations.

## Phase 3 motion control

The vendor `cmd_vel` callback builds a `CmdVelGenerator` for every
twist. The generator cycles indefinitely and computes foot height
from the gait phase and configured lift. A zero twist changes the
horizontal and yaw components to zero while retaining the lift trajectory.
An offline run measured 39.245 mm of maximum zero-twist foot lift and a
cycle boundary every 100 generator ticks at the baseline 2 s period.
Updates replace the active generator at a cycle boundary. The vendor
`interrupt` argument does not interrupt its command-velocity loop.
`Traveling.gait = -1` calls the asynchronous `stop_running` operation.
It clears the pending generator and the active gait continues to its
boundary. `Traveling.gait = 0` waits on that same stop and requests a
return to the stored pose. `gait = -2` queues the default pose directly.
The project uses asynchronous native drain followed by the default stance.
A mid-swing freeze or direct stance override can change which feet support
the body. The cycle boundary gives the vendor gait an opportunity to
complete the swing before the stance command.

The project owns the sole velocity ingress and calls the vendor gait object
in-process. It uses stock Gazebo position controllers to hold the commanded
stance. The simulation joint API publishes position targets immediately
regardless of its duration argument. The supervisor establishes every leg
publisher connection before commanding the startup stance, then checks actual
Gazebo joint tracking, body velocities and upright orientation before entering
the standing hold. Vendor source and the manufacturer launch are preserved.
The project injects a process-local sleep adapter so a backward ROS clock
jump can be handled without terminating the vendor gait thread. It reuses the
vendor odometry publisher without constructing the vendor ROS command node.

A lease expires at the first of 0.5 s since the last eligible receive on the
monotonic wall clock and 0.5 s since its source stamp in simulation time.
Future, old and out-of-order stamps cannot refresh it. Paused clocks stop
the simulated gait thread until physics resumes. The wall watchdog can still
revoke ingress and clear the pending gait while paused. Stale feedback,
missing Gazebo controller connections, missing running controllers, a dead
vendor gait thread and backward time changes block motion. Gazebo position
controllers hold their last target if the supervisor process disappears.
An unavailable position controller can prevent an upright hold. Those cases
need runtime fault recovery before motion is reauthorized.

The provisional cycle length is 0.8 s versus 2.0 s in the baseline, to reduce
the time before a cycle boundary while keeping the same command limits and
lift. The time to physical stationarity also depends on the Gazebo dynamics.
The results section reports the physical stop measured from actual body and
leg feedback and distinguishes it from service acknowledgement.

### Odometry investigation

`/odom/raw` integrates the currently applied gait parameters in 20 ms
increments, even when physical translation or rotation differs. A queued
twist changes the estimate at the gait boundary. A 0.8 s gait cycle
therefore integrates 32 mm at 0.04 m/s or 0.144 rad at 0.18 rad/s,
independent of the body trajectory. The physics hold transition does not
accumulate commanded motion in this estimate. The stock yaw
integrator rotates body-frame translation into its odometry frame.
The supervisor does not subscribe to `/odom/filtered` and retains that
command integration. `/simulation/ground_truth/odom` in the playroom and
`/gazebo/model_states` are reference streams. Neither sources the estimated
odometry or its TF. Body-frame comparison at each stream's initial pose
removes constant world-origin and heading offsets. The signs of the
principal measured motions agree with the commanded axes, while in-place
rotation includes unestimated planar drift. A constant frame offset
does not account for the direction-dependent and combined-motion errors.
Joint and body traces show ongoing dynamics as the integrated twist falls
to zero. Foot slip is plausible under the vendor tibia contact model.
The capture lacks contact-point forces and per-foot ground-relative
velocities, so it cannot separate slip from servo tracking and stance
transition dynamics.

The independent validation uses longer motion commands than the calibration
set. The offline candidate fits one zero-intercept gain per planar axis and
one for yaw, using displacements from the short profiles. It measures whether
a fixed scale generalizes across directions and combined motion. The fit does
not modify the published estimator or navigation TF. See the Phase 3 results
for measured errors and the estimator decision.

## Phase 1 baseline and controller

`baseline.launch` includes the original `jethexa_gazebo.launch`, including
the vendor world, robot description, controller configuration and state
publisher. The package starts the original high-level gait code through
`sim_gait.py`. The wrapper requires the vendor's `SIMULATE = True` and
replaces the gait module's OS reference in its own process. It skips the exact
`sudo renice -n -19 -p PID` call and rejects other shell commands made through
that reference. The vendor invokes this command once before its gait loop to
request a higher scheduler priority. The wrapper forwards `getpid()` so the
gait loop can construct the command, then skips the scheduling change. Live
validation recorded the skip message and changing joint targets from the
gait node.

The vendor URDF places `<static>true</static>` under a Gazebo extension
referencing `base_link`. Conversion with the installed SDFormat library
emits a model-level `<static>0</static>`. This shows that the annotation
does not set Gazebo's model static flag. Live Gazebo pose and joint feedback
confirmed the model responds to physics and gait commands.

## Phase 2 world and LiDAR

The playroom has a 5 × 4 m interior and 2.5 m perimeter walls. The south wall
has a 0.9 m wide opening with 2.1 m clearance. A primitive sofa, shelf, table,
foam block, bin and low step leave the centre clear. Each solid part has a
matching box collision. The room uses the baseline's 0.01 s ODE step and
100 Hz update target and reuses its floor friction coefficients. JetHexa
spawns at the vendor origin in the centre of the room.

The robot description includes the vendor Xacro and adds a Gazebo CPU ray
sensor at `lidar_visual_link`. The installed `libgazebo_ros_laser.so` plugin
is configured for `/scan` in that frame. SDFormat folds fixed links into
`base_link` and preserves the ray origin at (−0.023, 0, 0.25) m relative to
that link. The URDF remains the source for the fixed LiDAR transform. The
provisional scan geometry and rate are documented in the README and exposed
as launch arguments. The camera links are inherited from the vendor URDF.

## TF and odometry

| Interface | Source and role |
| --- | --- |
| `odom → base_link` | Vendor controller publishes `/jethexa_controller/middle_tf`. The vendor Python 2 relay subscribes in the matching namespace and broadcasts this edge. |
| `base_link → sensor frames` | Vendor `robot_state_publisher` consumes `/jethexa/joint_states` and publishes the URDF tree, including the fixed chain through `body_link` to `lidar_visual_link`. |
| `/odom/raw` | Vendor command-integrated gait estimate. It integrates velocities at a fixed 0.02 s per applied gait update. An optional filtered input can provide yaw for positional integration. |
| `/simulation/ground_truth/odom` | Gazebo model pose and twist, with parent label `gazebo_world` and child label `jethexa_gazebo_model`. The node never broadcasts TF. |

The playroom runtime probe observed one publisher per edge in the LiDAR
chain and resolved the full transform at a scan timestamp. Ground truth is
stamped at callback receipt with the current simulation clock because
`ModelStates` lacks a header. Gazebo publishes model twist in world
coordinates and the reference node rotates it into the model frame for
`Odometry`. Comparison uses relative planar displacement and yaw, each
expressed from its own initial pose. Model and estimator updates are paired
using the latest received estimate. The comparison is approximate at the
observed topic rates.

The raw estimate can accumulate error from slip, contact, scheduling and
kinematic mismatch. Physical deployment would need a robot-derived motion
estimate and validation against independent measurements. Reserve Gazebo
ground truth for simulation evaluation.

## Command safety assessment

The vendor gait generator uses 100 phases for a nominal 2 s tripod cycle.
Both velocity topics invoke the same callback and store the next generator in
the same slot. An active generator switches at its cycle boundary. A zero
Twist queues another generator with zero requested planar velocity and
unchanged step height. An offline generator probe measured 39.245 mm of peak
foot lift at zero commanded speed and a boundary every 100 phases. Code
inspection predicts a delayed transition to that stepping pattern. The
bounded trials measured the physical response and body drift. There is
no command-age check in the gait loop or callback. The latest generator can
continue cycling after the source disappears. The disconnect trial measured
0.123 m of additional forward travel before recovery zero. Commands on either
input can replace the pending generator based on callback order. In the
conflict trial the private reverse request took effect at a gait boundary
after the public forward request. See [test results](TEST_RESULTS.md).

The backward trial met the sustained body-speed criterion 3.08 simulation
seconds after zero. The other six trial windows ended without a confirmed
stop. The command-to-body delays of 0.22–0.68 simulation seconds describe the
sampled starts. A watchdog that forwards zero Twist inherits the gait
boundary delay. The diagnostic pause is confined to Gazebo experiments.

## Runtime validation access

IPv4 sockets, interface discovery, and a fresh loopback ROS core worked under
workspace-write permissions. The VM already had listeners on the default
simulation ports, so the trials used ROS port 15425 and Gazebo port 15426.
Gazebo 9 attempted to create `~/.gazebo/server-15426` and received
`Read-only file system` from the workspace sandbox. The scoped simulation
batch ran with approved access to the per-port directory.

## Resumed Phase 3 qualification

The `phase-3-integration` branch integrates Phase 2R supervisor diagnostics,
room and monitoring assets, with the existing supervisor, gait and configuration
as the shared execution path. The diagnostics preserve the 0.750 s feedback
freshness and 0.500 s watchdog. Historical captures and the historical
reporting definitions are retained. The new evaluation exports separate
trajectory, leg target, measured joint, contact and gyro streams.

The optional stance estimator uses URDF forward kinematics on actual Gazebo
joint positions and an independent simulated gyro. It performs no tracking
control. It publishes a separate estimate and quality stream without TF.
The [measurement compatibility and design assessment](evidence/phase-3-resumed/HARDWARE_AND_ESTIMATOR.md)
distinguishes the physical sensor capabilities from simulation instrumentation.
The [locomotion report](evidence/phase-3-resumed/LOCOMOTION.md) describes measured
contact and the controlled lift intervention.

## Phase 4 Gmapping architecture

The dedicated `mapping.launch` includes either supervised playroom
bring-up. ROS simulation time stamps the laser, TF and map streams.
Gmapping uses `/scan` in `lidar_visual_link`, `base_link` as the robot
frame, `odom` as the incremental pose frame and `map` as the global
correction frame. The existing robot state publisher owns the sensor
mount transforms. Gmapping owns `map -> odom`. The scan, TF and
occupancy map can be observed in the version-controlled RViz layout.

The default relay remains the sole `odom -> base_link` authority.
Selecting gyro or simulation truth disables that relay within the
dedicated mapping launch and starts one diagnostic bridge. The gyro
implementation integrates fresh measured rate and rotates the nominal
raw body velocity into its estimated heading. The truth bridge rebases
Gazebo pose to its launch origin and publishes a planar edge. Neither
bridge rewrites `/odom/raw`. There is no simultaneous origin for the
robot's odometry edge. Stop the session and use a new isolated master
between configurations.

The matching resolution is 0.05 m. Motion and temporal update thresholds
are intentionally modest for short pulses and the 10 Hz simulated scanner.
The fixed map bounds leave unknown space beyond the room. Approximate
visible-surface scoring casts rays against SDF collision boxes at
the measured base height plus the fixed sensor mount. It ignores the
small instantaneous tilt when tracing reference rays. Maps are scored
using a single initial rigid pose alignment without fitting geometry.
Confidence in collision traversability or real-world odometry requires
separate evidence.

Phase 3 remains unresolved. The 0.500 s watchdog and 0.750 s freshness
limit, authorization, native gait drain and standing checks remain
active. A mapping run that loses availability or fails the sustained
stop check aborts. End-to-end mapping success provides no unrestricted
locomotion or autonomous-navigation qualification.

## Phase 5 AMCL localization architecture

`localization.launch` starts the selected simulated playroom, loads a saved
Phase 4 occupancy grid through `map_server`, and runs AMCL. AMCL is the
only `map -> odom` publisher in this launch. Raw command-integrated
odometry remains the default for `odom -> base_link`. The existing
`robot_state_publisher` supplies `base_link -> body_link -> lidar_visual_link`.
AMCL uses ROS simulation time, `/scan`, `/initialpose`, `/amcl_pose`,
and `/particlecloud`. The optional gyro mode reuses the existing Phase 4
bridge for isolated runs. It retains raw linear velocities and integrates
simulated IMU yaw rate. The explicitly selected `truth` mode is a diagnostic
bridge and is outside operational qualification.

Both room maps are actual Phase 4 raster products at 0.05 m resolution.
Their YAML origin is the lower-left raster coordinate in `map`. To
score localization, the evaluator applies a fixed rigid world-to-map
registration derived from the first Phase 4 scan with paired truth,
map-to-odom and odom-to-base samples. With transforms written as parent
from child, this gives `T_map_world = T_map_odom T_odom_base inv(T_world_base)`.
The simple origin is within 6 µm
of the simulator origin at that anchor. The realistic transform translates
the origin by approximately (+1.000, −0.150) m and rotates −1.571 rad.
The capture, anchor timestamp, image hash and YAML hash are recorded.
World ground truth from `/simulation/ground_truth/odom` is interpolated
to each pose's scan timestamp for scoring. The evaluator rejects
unregistered map hashes. The final harness derives seed poses from declared spawn coordinates and a
nominal launch datum, then adds the declared offset. The separately
registered world-to-map transform is used for evaluation. Registration
aligns the coordinate systems near the anchor, so distortion elsewhere
and the 0.05 m grid discretization contribute to the measured errors.

Melodic AMCL 1.16.7 supports `omni-corrected`, which models translation,
rotation and translation perpendicular to reported travel. That matches
JetHexa's commanded lateral capability. Its noise coefficients start
at 0.2, and do not model every interaction between gait, command-integrated
odometry and actual support. The likelihood field uses up to 60 samples
from the 721-ray scan and a 0.15 m hit spread. The particle filter adapts
between 500 and 3000 configured particles, using 20 mm and 0.035 rad
motion-update thresholds. Small pulses can yield few new
`/amcl_pose` messages even while AMCL republishes its transform.
The evaluation retains both direct pose observations and a scan-rate
TF-propagated track through that transform and odometry.

Stationary trials use a passive first second followed by a no-motion request
every 0.25 simulated seconds. The request forces processing of a subsequent
scan without commanding any movement. The reported covariance is AMCL's
posterior spread and cannot validate the hypothesis by itself. Global
initialization and intentionally wrong local priors are scored separately.
The dropout diagnostic removes a specified scan sector as NaNs on a
separate topic and provides a repeatable approximation of missing returns.
The changed-obstacle diagnostic enables existing realistic-playroom props.
Actual obstruction of a physical LiDAR and relocation after kidnapping
remain outside these experiments.

The motion supervisor and its 0.750 s feedback freshness and 0.500 s
command watchdog settings are unchanged. Every movement case takes a
manual lease for a single fixed pulse, cancels, and checks physical and
supervisor standing before the next pulse. The provisional engineering
limits, raw artifacts and measured outcomes are linked from the
[Phase 5 evidence](evidence/phase-5/RESULTS.md).

The AMCL package was built in a user-owned catkin overlay against the
VM's installed Melodic dependencies. The source revision for the
omnidirectional model and no-motion service is recorded with the
[AMCL source](https://github.com/ros-navigation/navigation/tree/c81a8b1da643a58fe31957b6da2aa02f1ddc3fc7/amcl).

## Phase 6 isolated navigation

`navigation.launch` composes the Phase 5 AMCL and map_server launch with
ROS Melodic Navigation 1.16.7. NavFn plans in `map`. DWA consumes the
original raw odometry, with the rolling costmap in `odom`. AMCL owns
`map -> odom`. The launch remaps every move_base velocity output to
`/phase6/diagnostic/cmd_vel`. The stationary harness checks that its own
recorder is the sole subscriber, checks that the supervisor denies
navigation authorization, and observes idle posture. The robot body
reference stays in the capture to measure any standing drift. Recovery
behavior lists and the default clearing rotation are disabled. The command
ceilings are 0.025 m/s planar and 0.12 rad/s yaw for the diagnostic planner.
These parameters describe hypothetical trajectories. The upstream
DWA source stores its stop-time-buffer parameter. It supplies no measured
JetHexa braking bound. Phase 3 retains
the movement safety decision and the 0.500/0.750 s thresholds.

The source map remains the saved 0.05 m Phase 4 occupancy grid. A separate
planning-map relay encodes saved unknown cells as lethal so obstacle
raytracing cannot open unknown areas. Static and laser obstacle layers
feed both global and local costmaps before inflation. AMCL still receives
the original map. NavFn uses zero goal tolerance and unknown traversal
disabled. The diagnostic laser relay rejects messages older than 0.45 s
or more than 0.05 s in the future. Obstacle observations are expected
within 0.45 simulation seconds. Receipt, map marking, path recalculation
and motion output suppression have separate measurements. The configured
4 Hz global and 8 Hz local update loops publish at up to 4 and 5 Hz.
Gazebo pause and host-clock faults remain under the prior safety scope.

### Footprint and sensing limits

Parsing the vendor collision STL gives a central body span of about
218 × 167 mm. Historical 20 and 30 mm/s contact captures paired Gazebo
tibia-link poses with the base pose and transformed the collision
vertices into the base footprint plane. Sampled radii reached about
262 mm while idle and 269 mm in gait drain. The earlier design sampling
measured foot centers up to 240 mm over a wider command grid. The
navigation footprint is a 12-sided polygon with 0.280 m circumradius
and 0.010 m padding. The survey uses a 0.295 m circumscribed disk for
rotation-independent clearance. The additional 0.080 m reporting target
allows for roughly 0.048 m Phase 5 motion-localization P95 and the
0.030 m prior stopping-distance target at this engineering scale.
The 0.48 m soft inflation is a path preference. Neither quantity
establishes physical clearance under an unreliable stop.

The survey projects Gazebo box collisions and conservative rectangular
bounds for cylinders and spheres from the supplied room assets. It
checks obstacles intersecting 15–300 mm above the floor. This captures
supports below the scan layer, while allowing thin floor coverings.
The settled LiDAR plane is approximately 0.16 m above the floor, based on
the recorded Gazebo base height and the 0.25 m URDF offset. It cannot
directly observe a 45 mm floor box, thin cables, low cabinet feet, or any
other geometry entirely below its plane. Higher surfaces and occlusion
also limit observability. A return from one furniture part cannot
establish clearance around every part of that furniture.

### Reference isolation

`navigation_reference.launch` uses a fresh loopback master. Its own
planar process owns TF, pose and odometry and raycasts against known
simulation geometry. It integrates bounded diagnostic commands with
a wall-time watchdog and disables reference integration during simulated
localization or scan loss. It uses the same NavFn, DWA and costmap
interfaces, with its odometry on `/phase6/reference/odom`. Tests on this
fixture represent idealized navigation logic.

Implementation details for move_base, NavFn, DWA and the costmap
plugins are pinned to the upstream [Melodic Navigation revision](https://github.com/ros-navigation/navigation/tree/c81a8b1da643a58fe31957b6da2aa02f1ddc3fc7).
The [Phase 6 evidence](evidence/phase-6/RESULTS.md) contains scenario results,
planner output and runtime captures.

### Phase 6 reliability refinement

The new guard observes the native move_base action, NavFn route, raw
diagnostic Twist, saved map, live global costmap, scan and pose. It computes
an occupancy-only conservative swept bound using a disk that contains the
entire padded leg envelope at every heading. It rechecks the current pose
and a short command rollout. Gazebo survey geometry is confined to
evaluation and the separately labelled reference scan fixture. A
rejected path inhibits diagnostic output while the planner is free to
try a fresh route.

The reference subscribes exclusively to the guard's validated topic.
The stationary JetHexa launch has no movement consumer on that topic.
Raw planner samples remain available for analysis. The restricted
crawl sampler uses longitudinal translation and turning. The optional
holonomic sampler adds lateral motion and the diagnostic directional
policy can reject lateral-dominant samples. The
[refinement report](evidence/phase-6-refinement/RESULTS.md) describes
the observed path availability and blind-zone trade-offs.

## Phase 7 following

The [Phase 7 architecture](PHASE7_FOLLOWING.md) defines the target
schema, acquisition gates, observation pose scoring and action lifecycle.
Following leases are bound to the exact action ID and carry a dynamic
target keep-out for independent checking by the existing navigation
guard. The launch runs on the isolated reference master. The
follower has no Twist publisher and the reference consumes only
validated diagnostic commands. The
[Phase 7 evidence](evidence/phase-7/RESULTS.md) distinguishes synthetic
observations from metric reference evaluation and from real perception.

## Phase 8 human–robot interaction

Phase 8 adds offline speech commands and WAV synthesis, prioritized responses, and structured caregiver events. Tests used synthetic speech and isolated reference navigation, with a separate stationary Gazebo check. Phase 3 motion qualification remains incomplete.

[HRI design](PHASE8_HRI.md) · [Personal demonstration](PHASE8_DEMO.md) · [Measured results and evidence](evidence/phase-8/RESULTS.md)
