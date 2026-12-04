# Phase 3 development protocol

Start each trial on a fresh supervised Gazebo launch. Use the Phase 1–2
velocity magnitudes, headless empty world and 20–25 Hz command updates.
Use 0.7 simulation seconds for stopping trials, with 1.4 seconds of input
for the held-out odometry set. Both use independent fresh launches.
Observe 3.7 simulation seconds after the request. A sustained stop starts
at the first body sample after the last observed violation, provided both
body and joint streams cover another 0.5 simulation seconds with planar
body speed below 0.02 m/s, body angular speed below 0.10 rad/s and each
measured leg joint below 0.10 rad/s throughout. Final posture also requires
absolute roll and pitch below 0.10 rad and body height within 30 mm of the
pre-trial stance. The body speed and window retain the baseline limits.
The leg and posture checks add stricter requirements. Record every attempt.
Measure dispatch latency from the local request marker to the supervisor's
first draining transition. Disconnect latency includes the lease expiry.
Measure travelled path as summed horizontal sample increments, angular
residual as peak absolute yaw excursion, and leg residual as the largest
joint-angle excursion after the request.

Use five repeats each for forward, backward, lateral, rotation, disconnect,
conflict and emergency stop. Include a playroom check and single pause,
clock reset and controller fault probes. Include combined motion and hold
back the distinct 1.4 s profiles from any estimator choice. For displacement
errors express both trajectories in each stream's initial heading frame.
Report relative translation and yaw only above 5 mm and 0.02 rad of truth.
Gazebo feedback is captured independently and is never wired into odometry.
