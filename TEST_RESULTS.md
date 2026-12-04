# Test results

## Observed in the development environment

| Check | Evidence |
| --- | --- |
| Environment | Ubuntu 18.04.6 LTS, ROS Melodic workspace, Gazebo 9.0.0. |
| Build | `catkin build toddler_sim --no-deps` completed for the new package, with eight other packages skipped and no build warnings. |
| Launch parsing | `roslaunch --nodes` listed the expected baseline and playroom nodes, including the optional Gazebo GUI and RViz when requested. |
| SDF parsing | The installed SDFormat library parsed the custom world and converted both expanded URDFs. The vendor baseline converts to a dynamic model. The playroom conversion retains the ray sensor, plugin, topic, frame, range, angle settings and mount. |
| Sensor plugin | The local plugin file exists. Its RayPlugin dependency is supplied by the Gazebo 9 plugin directory when Gazebo's environment is sourced. |
| Vendor generator probe | Both 40 mm/s and zero velocity reached cycle boundaries at phases 100 and 200. Peak output foot lift was 39.986 mm and 39.245 mm respectively. This measured generated targets without Gazebo physics. |
| Script syntax | Python 3 compiled all scripts. Python 2 compiled the reference odometry and scan-check scripts. |
| Manufacturer source | All work was confined to the new package, generated catkin build metadata and temporary diagnostics. The manufacturer launch is included unchanged. |

## Runtime acceptance

| Criterion | Result |
| --- | --- |
| Repeatable launch and Gazebo spawn | Blocked before ROS master startup |
| Joint controllers running and high-level gait operation | No runtime evidence |
| Topic connectivity and sole live TF authority | No runtime evidence |
| Forward, backward, lateral, rotation and playroom movement | No measured displacement or yaw |
| Zero command, publisher termination and opposing inputs | No runtime evidence |
| Command-to-motion latency and stop time/distance | No measurements |
| Command-integrated odometry versus Gazebo pose | No measured error |
| Valid scan, simulation timestamps, wall and obstacle returns, RViz | No runtime evidence |

No ROS or Gazebo processes were observed during the preflight process
inspection. Both the baseline and playroom launches failed in ROS network-interface discovery with
`OSError: [Errno 1] Operation not permitted`. Creating an IPv4 socket for a
loopback-only bind failed with the same permission error. `rosparam get
/use_sim_time` could not communicate with a master. The standalone `gz sdf`
command also failed in `getifaddrs`. The SDFormat library worked directly
without starting Gazebo transport. The first launch attempt before building
also failed to find the package on the workspace package path. Building and
re-sourcing resolved package discovery.

## Reproduce the offline checks

```zsh
cd ~/jethexa_vm/src/toddler_sim
source scripts/session.zsh
roslaunch --nodes toddler_sim baseline.launch
roslaunch --nodes toddler_sim playroom.launch gui:=true rviz:=true
xacro ../jethexa_description/urdf/jethexa.urdf.xacro > /tmp/toddler-baseline.urdf
xacro urdf/playroom.urdf.xacro > /tmp/toddler-playroom.urdf
g++ evidence/sdf_check.cc -o /tmp/toddler-sdf-check $(pkg-config --cflags --libs sdformat)
/tmp/toddler-sdf-check /tmp/toddler-baseline.urdf > /tmp/toddler-baseline-model.sdf
/tmp/toddler-sdf-check /tmp/toddler-playroom.urdf > /tmp/toddler-playroom-model.sdf
/tmp/toddler-sdf-check worlds/playroom.world > /tmp/toddler-playroom-world.sdf
rg -n '<static>|playroom_lidar|libgazebo_ros_laser' /tmp/toddler-*-model.sdf
python3 -m py_compile scripts/*.py
python3 evidence/probe_gait.py
python2 -m py_compile scripts/check_scan.py scripts/reference_odom.py
ldd /opt/ros/melodic/lib/libgazebo_ros_laser.so
```

## Runtime measurement method

The [README](README.md) gives the launch, inspection and data capture commands.
The motion diagnostic waits for a centre spawn, two gait inputs and 19 running
controllers. It records Gazebo model pose and speed and pairs them with the
most recent command-integrated estimate. To interpret the CSV and summary:

- Treat the first 5 mm of translation or 0.02 rad of yaw after first command
  receipt as the motion onset. Compare those thresholds with observed idle drift.
- Interpret stop time as the first model sample after recovery zero with speeds
  below 0.02 m/s and 0.10 rad/s through the end of capture, with at least
  0.5 s of confirmation. A null result means that criterion was not observed.
- Compare the net and cumulative planar distances after recovery zero. Treat
  the end-of-trial physics pause as a safeguard.
- Inspect motion and estimated velocity during the disconnect gap before
  recovery. Compare the signed estimated velocity and model movement against
  the overlapping pending-command windows for the conflict trial.
- Use simulation timestamps for measured latency and error. Command durations
  are bounded by wall time, so check the captured simulation span before drawing
  conclusions about a full gait cycle. Repeat trials on fresh launches if the
  VM runs sufficiently slowly that the sample window misses a gait boundary.
