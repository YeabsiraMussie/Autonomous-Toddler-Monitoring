# JetHexa development checkpoint before VM shutdown

Saved on December 5, 2026, Pacific time. Phase 2R includes the approved Sweet Home 3D design, realistic Gazebo playroom, validated timekeeping correction, and supervised experiment monitor. The separate Phase 3 worktree remains on its own branch.

## Worktrees and saved evidence

| Worktree | Branch | HEAD at checkpoint |
| --- | --- | --- |
| `/home/hiwonder/jethexa_vm/phase-2r` | `phase-2r-realistic-playroom` | `d8106ec` |
| `/home/hiwonder/jethexa_vm/src/toddler_sim` | `master` | `e114388` |

Both worktrees were clean. The VM-local recovery bundle at `/home/hiwonder/jethexa_vm/shutdown-checkpoint/toddler_sim.bundle` contains both branch histories. The vendor packages and catkin underlay are in the original workspace.

- `3713e47` preserves the approved native design and its editable SH3D file.
- `35380ae`, `1929db9`, and `c012a42` contain the Gazebo conversion, level doorway apron, and Phase 2R qualification.
- `439ca84` adds supervisor diagnostics. `fc42391` records the VM timekeeping correction, 35-minute disarmed matrix, and supervised motion validation.
- `d8106ec` adds the experiment monitor, its README instructions, and four measured runs. The runs contain reports, CSVs, and 28 PNG graphs.

[Gazebo qualification](../../evidence/phase-2r/ACCEPTANCE.md) · [Timekeeping and supervised motion](../../evidence/timekeeping/REPORT.md) · [Experiment monitor report](../../evidence/experiment-monitor/REPORT.md) · [Phase 3 results](../../TEST_RESULTS.md)

The [supplemental evidence](../../evidence/phase-2r/supplemental/) contains the extra Sweet Home 3D review images and the pre-fix feedback investigation. The full scratch archive and its checksums are retained under `/home/hiwonder/jethexa_vm/shutdown-checkpoint` on the VM.

GitHub destination https://github.com/YeabsiraMussie/Autonomous-Toddler-Monitoring

Recover the manufacturer packages from the authorized Hiwonder ROS Melodic simulation workspace or original installation media. The project uses its supplied robot model and underlay. The independent teleoperation dependency comes from https://github.com/ros-teleop/teleop_twist_keyboard at `8e1e14fdebd31b8e37ec1a453fe7c7fcf03e7648`.

## Timekeeping and remaining work

VMware Tools periodic time synchronization reported `Disabled`. Ubuntu `systemd-timesyncd` was active and the system clock was synchronized. Check both settings after restart before running a trial. The 0.750 s feedback freshness limit and 0.500 s watchdog are unchanged.

Full uninterrupted doorway traversal with all six legs clearing the frame remains unqualified. Several floor-level props remain below the LiDAR scan plane. Planar raw odometry error is measurable and has no experiment-monitor pass threshold. The demonstrated monitor tests cover bounded simulated motion and confirmed stationary holds.

After restart, use the standard room and run a short forward experiment to establish a fresh baseline. Keep doorway qualification and any Phase 3 integration as separate follow-up tasks.

## Rebuild and launch after restart

The manufacturer and original project workspace already has its underlay at `/home/hiwonder/jethexa_vm/devel`. If the underlay itself needs rebuilding, use:

```zsh
cd /home/hiwonder/jethexa_vm
source /opt/ros/melodic/setup.zsh
catkin build
```

Rebuild the separate Phase 2R overlay in `/tmp`:

```zsh
mkdir -p /tmp/jethexa-phase2r-demo/src
cd /tmp/jethexa-phase2r-demo
[[ -e src/toddler_sim ]] || ln -s /home/hiwonder/jethexa_vm/phase-2r src/toddler_sim
catkin config --extend /home/hiwonder/jethexa_vm/devel --install
catkin build toddler_sim --no-deps
```

Check time synchronization and source this environment in both terminals:

```zsh
vmware-toolbox-cmd timesync status
timedatectl status
source /tmp/jethexa-phase2r-demo/install/setup.zsh
source /usr/share/gazebo/setup.sh
export TODDLER_SIM_ROS_PORT=17525 TODDLER_SIM_GAZEBO_PORT=17526
export ROS_MASTER_URI=http://127.0.0.1:17525
export GAZEBO_MASTER_URI=http://127.0.0.1:17526
export ROS_IP=127.0.0.1 GAZEBO_IP=127.0.0.1
export GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
export ROS_HOME=/tmp/jethexa-phase2r-demo/ros ROS_LOG_DIR=/tmp/jethexa-phase2r-demo/ros/log
unset ROS_HOSTNAME
```

In terminal 1, start the standard playroom:

```zsh
python3 /home/hiwonder/jethexa_vm/phase-2r/scripts/check_ports.py &&
  roslaunch toddler_sim realistic_playroom.launch variant:=standard gui:=true rviz:=true
```

For the hazard-test preset, stop the standard launch first and substitute `variant:=hazard_test`. To use the original basic room from the isolated overlay, launch `roslaunch toddler_sim playroom.launch gui:=true rviz:=true` after the same port preflight.

In terminal 2, once the supervisor reports idle with a null latch, run a bounded test:

```zsh
rostopic echo -n 1 /motion/status
rosrun toddler_sim monitor_experiment.py forward --duration 1.4 --speed 0.04 \
  --output /home/hiwonder/jethexa_vm/experiment-runs
```

To close the demo, run `rosservice call /motion/cancel`, confirm idle with `rostopic echo -n 1 /motion/status`, then press Ctrl+C in terminal 1.
