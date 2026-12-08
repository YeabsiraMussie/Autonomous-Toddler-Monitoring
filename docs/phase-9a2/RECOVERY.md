# Phase 9A.2 recovery

Use Ubuntu 18.04, ROS Melodic, Gazebo 9 and Catkin Tools on the simulation VM. Keep the original manufacturer packages and the root Catkin devel space at `~/jethexa_vm/devel`. The previous project checkout resolves to Phase 8 through that devel space. The explicit Phase 9A.2 overlay selects a different copy of `toddler_sim`.

## Verify the installed dependencies

```zsh
source ~/jethexa_vm/jethexa_dependencies_ws/slam-session.zsh
print -r -- "$CMAKE_PREFIX_PATH" "$ROS_PACKAGE_PATH"
for package in gmapping openslam_gmapping amcl move_base navfn dwa_local_planner map_server costmap_2d; do
  rospack find "$package"
done
rosstack find slam_gmapping
ldd ~/jethexa_vm/jethexa_dependencies_ws/install/lib/gmapping/slam_gmapping
```

`slam_gmapping` is a metapackage. The live executable is in `gmapping`. This release of Catkin Tools skips metapackage installation, so the recovery has the metapackage manifest installed separately. The manifest does not participate in runtime startup.

If the overlay is lost, build a fresh copy from the sources in `Graduation_Project_Backup/02_Manufacturer_Software/Eligible_Dependencies/ROS_Sources`. Keep any existing overlay intact. The following commands assume the exact destination below is missing and that the system packages `map_server` and `costmap_2d` are present.

```zsh
dep=~/jethexa_vm/jethexa_dependencies_ws
backup=~/jethexa_vm/Graduation_Project_Backup/02_Manufacturer_Software/Eligible_Dependencies/ROS_Sources
mkdir "$dep" &&
  mkdir -p "$dep"/{src/navigation,.catkin_tools}
cp -a "$backup"/{openslam_gmapping,slam_gmapping} "$dep/src/"
for pkg in amcl nav_core navfn dwa_local_planner move_base base_local_planner clear_costmap_recovery rotate_recovery move_slow_and_clear; do
  cp -a "$backup/p5-navigation/$pkg" "$dep/src/navigation/"
done
source /opt/ros/melodic/setup.zsh
catkin locate -w "$dep"
catkin config -w "$dep" --extend /opt/ros/melodic --install --cmake-args -DCMAKE_BUILD_TYPE=Release
catkin build -w "$dep" -j4 -p2
cp ~/jethexa_vm/phase-9a2-ws/src/toddler_sim/docs/phase-9a2/dependency-session.zsh "$dep/slam-session.zsh"
```

The empty `.catkin_tools` directory establishes the nested workspace boundary before running Catkin. Check the printed workspace path before accepting the configuration. For only the metapackage manifest, copy the unmodified `$dep/src/slam_gmapping/slam_gmapping/package.xml` to `$dep/install/share/slam_gmapping/package.xml` after a successful build.

## Restore or roll back without switching an existing worktree

The verified baseline is `9f3683655c3287f8c70cf12520062ea434be7266` on `phase-9a1-integration-readiness`. From a clone with the Phase 9A.2 ref present, a fresh workspace can be constructed as follows. Use this location only if the destination is missing.

```zsh
root=~/jethexa_vm
ws="$root/phase-9a2-ws"
mkdir "$ws" && mkdir -p "$ws/src" "$ws/.catkin_tools"
git -C "$root/src/toddler_sim" worktree add "$ws/src/toddler_sim" phase-9a2-interactive-simulation
source "$root/jethexa_dependencies_ws/slam-session.zsh"
catkin config -w "$ws" --extend "$root/devel" --install
catkin build -w "$ws" -j4 -p2
source "$ws/src/toddler_sim/scripts/interactive_session.zsh"
rospack find toddler_sim
```

A branch already checked out elsewhere can be restored into a new worktree with `git worktree add --detach <new-path> <verified-commit>`. Keep it at the same workspace/src/toddler_sim depth for the session script.

To return to the original research simulation, open a fresh Zsh terminal, source `~/jethexa_vm/jethexa_dependencies_ws/slam-session.zsh` and run the original launch command. To return to the Phase 9A.1 software, also source `~/jethexa_vm/phase-9a1-ws/install/setup.zsh --extend`. Neither operation requires switching branches or removing worktrees. The `--extend` is required here to retain the recovered navigation packages in the runtime environment.
