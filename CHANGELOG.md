# Changelog

## 0.1.0

- Added the project-owned baseline and playroom launches.
- Added a primitive playroom, ray LiDAR Xacro and RViz configuration.
- Reused the manufacturer odometry TF relay and added Gazebo reference odometry.
- Added Zsh setup, port preflight, bounded motion trials and a timestamped scan check.
- Recorded offline verification and the local socket restriction blocking runtime acceptance.

### Runtime validation follow-up

- Recorded the process inventory, loopback preflight failure and rejected scoped
  launch request.
- Added the per-requirement runtime acceptance checklist. Simulation code was
  unchanged.

### Phase 1 and 2 runtime validation

- Added loopback port overrides for sessions with occupied default ports.
- Repaired the simulation gait wrapper's PID lookup and added runtime checks
  for changing joint targets and pre-command drift.
- Recorded Gazebo motion, stopping, odometry, LiDAR and TF measurements from
  fresh baseline and furnished playroom launches.
