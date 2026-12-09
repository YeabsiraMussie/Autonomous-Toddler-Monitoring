# Pilot outcomes

| Trial | Observation | Resolution |
| --- | --- | --- |
| Isolated port 19426 in the execution sandbox | Gazebo aborted while creating its per-port log directory under the read-only user home. | Used the pre-existing Gazebo log directory for port 15426 and ROS master port 19425. |
| Nested COLLADA export | Gazebo 9.0 stalled while parsing animation. The standalone probe exceeded 1.3 GiB. GDB found it in LoadAnimationSet. | Used a flat animation timeline. The nested loader loop neglects to advance its XML pointer. |
| COLLADA triangles with flat animation | Ogre aborted the GUI during software vertex blending because two submeshes had no weights. | Used triangular polylists and verified weights on all eight submeshes with the installed Gazebo loader. |
| Factory actor with its own model plugin | The factory spawned the actor, but the frame subscriber was absent. | Loaded a system plugin in animated mode and waited for robot joints before spawning the actor. |
| GUI soak before tuning neutral pose | All six states executed for 300.09 wall seconds. Standing knees looked too flexed and seated hips looked high above the floor. | Reduced standing knee flexion and lowered the seated pelvis. [Pilot summary](animated-pilot-summary.json) |
| First comparison baseline recording | The recording shell returned signal 15. Raw output was incomplete. | Repeated a shorter timed baseline run. |
