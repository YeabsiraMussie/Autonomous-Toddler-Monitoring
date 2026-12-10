# Presentation rehearsal results

The implementation uses the geometric actor from Phase 9A.2 and reuses the realistic playroom, AMCL and Phase 6 move_base configuration. The room world comparison differed only in GUI camera pose. Commands for JetHexa gait were excluded by the original disarm flag, and no navigation action or velocity commands were sent by the presentation. Both manual and navigation gait authorization probes were denied.

The final installation was tested with Gazebo and RViz active. Three reset-and-play cycles ran in one initialized graph and share AMCL initialization. All restored child XY (0.25, 0.30), and ended at (-0.02, 0.64). The first cycle included a pause/resume test and screenshot sampling. The last two ran without a planned pause. The verifier checked both plan frame and plan poses. The global and local costmap frames were map and odom, and AMCL supplied map-to-odom.

| Cycle | Simulation seconds | Wall seconds | Effective real-time factor | Peak observed body drift | Peak observed yaw drift | Candidate point counts |
|---|---:|---:|---:|---:|---:|---|
| 1 | 47.00 | 70.00 | 0.671 | 0.535 mm | 0.064° | 31, 26 |
| 2 | 47.00 | 55.11 | 0.853 | 0.248 mm | 0.098° | 31, 26 |
| 3 | 47.00 | 55.22 | 0.851 | 0.236 mm | 0.065° | 31, 26 |

Both displayed routes per cycle were returned by the actual move_base make-plan service using NavFn. The plans ended at candidates approximately one metre from the Gazebo target; the validation applied the Phase 6 swept disk against saved and global lethal/unknown occupancy. The lowest bound was 69.7 mm in these tests. This is a map-model clearance score, not an actual physical safety clearance. Body position and yaw values are sampled Gazebo drift, not executed movement.

The original-camera pilot returned two feasible routes per cycle but cropped the robot from the view. The next pilot camera corrected the viewpoint. It exposed a Melodic service compatibility issue: the planner filled the pose list but left the enclosing Path frame empty, so RViz rejected the path. The final presentation assigns map to the enclosing Path and preserves its original poses. The preview is a side-by-side composition of two authentic same-session renders with desktop chrome cropped. The draft desktop recording was unsuitable because the terminal overlapped the windows; no review video is distributed.

Gazebo and RViz render in the VM. A live rehearsal with the recorder enabled should precede the final take. Aim for 52–55 s by trimming stationary holds from the actual capture if rendering or recording increases wall duration. Preserve the movement segments at their recorded speed.
