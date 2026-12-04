# Technical report

## Phase 1 baseline and controller

`baseline.launch` includes the original `jethexa_gazebo.launch`, including
the vendor world, robot description, controller configuration and state
publisher. The package starts the original high-level gait code through
`sim_gait.py`. The wrapper requires the vendor's `SIMULATE = True` and
replaces the gait module's OS reference in its own process. It skips the exact
`sudo renice -n -19 -p PID` call and rejects other shell commands made through
that reference. The vendor invokes this command once before its gait loop to
request a higher scheduler priority. The process keeps ordinary scheduling
under the wrapper. The sandbox prevented a live check of the resulting loop
timing.

The vendor URDF places `<static>true</static>` under a Gazebo extension
referencing `base_link`. Conversion with the installed SDFormat library
emits a model-level `<static>0</static>`. This shows that the annotation
does not set Gazebo's model static flag. Actual contacts, falling and
locomotion remain runtime checks.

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

The TF authorities above follow the launch wiring. Live authority and
timestamp checks are pending. No map frame is introduced. Ground truth is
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
physical response and body drift require Gazebo measurements. There is
no command-age check in the gait loop or callback. The latest generator can
continue cycling after the source disappears. Commands on either input can
replace the pending generator based on callback order. These are
source-derived findings. No stopping time or displacement has been measured.

Before autonomous movement, complete the bounded trials and agree on
acceptance limits for baseline rest noise, worst-case latency, stopping time
and path distance. If the controller exceeds those limits, seek approval for
a single-input arbiter with stale-command expiry, bounded commands, and a
controller-supported stop or settle path whose worst-case delay is measured.
A watchdog that only forwards zero Twist inherits the gait boundary delay.
The current diagnostic pause is confined to Gazebo experiments.

## Runtime validation access

The follow-up process inventory found no visible ROS master or Gazebo process.
Loopback port availability remains unverified because IPv4 socket creation
failed in the restricted shell. A scoped baseline launch request was rejected
by the session's automatic escalation policy before execution. The offline
gait probe cannot establish physical stepping, displacement, or stopping
performance. Runtime acceptance requires a session that can approve narrowly
scoped local-socket commands or a regular VM terminal.

After runtime acceptance, the recommended next phase is command-safety
validation and, subject to approval, implementation of a bounded command
arbiter, timeout and verified stop path if the observed behaviour requires it.
