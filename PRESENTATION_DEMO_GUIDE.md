# Presentation navigation demonstration

This take shows the original geometric Phase 9A.2 proxy, the furnished room, AMCL localization, live costmaps, and a genuine NavFn candidate plan. JetHexa is deliberately disarmed. The amber arrow shows the computed bearing, and its direction is independent of the stationary robot's orientation. No navigation action is sent. The demonstration publishes no robot motion commands and does not use camera-based detection.

## Launch

Use two Zsh terminals. Close any earlier demo using the same ROS/Gazebo ports. The recovered dependency workspace and original manufacturer underlay are prerequisites.

Build only when restoring the demonstration workspace or after source changes. Its source checkout should be at `~/jethexa_vm/presentation-ws/src/toddler_sim`.

```zsh
root=~/jethexa_vm
ws="$root/presentation-ws"
source "$root/jethexa_dependencies_ws/slam-session.zsh"
mkdir -p "$ws/.catkin_tools"
catkin config -w "$ws" --extend "$root/devel" --install
catkin build -w "$ws" -j4 --no-status
```

Terminal 1 launches both windows. The room physics, models, map, localization and costmap settings come from the previous implementations. The presentation world changes only the starting GUI camera pose to `-1.58 -1.62 1.80 0 0.66 0.73` in world coordinates (metres and radians).

```zsh
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source ~/jethexa_vm/presentation-ws/src/toddler_sim/scripts/presentation_session.zsh
rosrun toddler_sim check_ports.py &&
  roslaunch toddler_sim presentation_navigation.launch
```

Terminal 2 verifies readiness before recording. The start service is advertised after the standing supervisor, AMCL, map and both costmaps have initialized.

```zsh
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source ~/jethexa_vm/presentation-ws/src/toddler_sim/scripts/presentation_session.zsh
rostopic echo -n 1 /motion/status
rostopic echo -n 1 /presentation/state
rostopic info /presentation/candidate_path
```

The supervisor should show idle and no source or latch. The presentation should show elapsed time zero and healthy idle.

## Arrange and record

1. Focus Gazebo and press **Super+Left**. Focus RViz and press **Super+Right**. If tiling shortcuts are unavailable, drag and resize each window to occupy half the display.
2. Collapse the Gazebo side panel or drag it narrower. If needed, orbit slightly while keeping JetHexa and the toddler in frame. The saved camera starts above the south-west area and looks down toward the central rug.
3. RViz starts top-down in `map` at scale 117, centred at (1, 0). Keep the saved map, global inflation, AMCL pose, candidate plan and target markers visible. Local costmap is available as an optional overlay and starts hidden to keep the frame readable. The two costmaps have different frames, `map` and `odom`.
4. Hide terminals. Start the screen recorder before playing. Ubuntu file pickers can open the saved screenshots independently of the ROS session.

Run the following from Terminal 2, then hide it during the five-second delay. Trim the lead-in while editing.

```zsh
sleep 5
rosservice call /presentation/play "data: true"
```

| Simulation time | Picture |
|---|---|
| 0–8 s | Stationary JetHexa and geometric toddler. RViz shows saved map and localization. |
| 8–17 s | Toddler moves to the first nearby waypoint. Amber arrow updates its bearing. |
| 18–31 s | The planner proposes an observation point approximately 1 m from the synthetic target. Accepted candidate path is shown in teal. |
| 32–40 s | Toddler moves to the second waypoint. The displayed candidate is still the earlier proposal until replanning. |
| 41–47 s | Second candidate appears and the sequence holds the final view. |

Screen timing follows simulation performance. The two uninterrupted rehearsals took 55.11 and 55.22 wall seconds. Record through the second candidate and hold briefly. Aim for a 52–55 second edit by trimming the lead-in or stationary holds. A capture and pause rehearsal took 70 seconds. Keep the motion segments at recorded speed. See the [verification results](evidence/presentation-navigation/RESULTS.md) and [split-screen preview](evidence/presentation-navigation/split-screen.png).

## Pause, retry and shut down

```zsh
rosservice call /presentation/play "data: false"
rosservice call /presentation/play "data: true"
rosservice call /presentation/reset
rostopic echo -n 1 /presentation/state
```

Reset pauses and restores the visual proxy at its first waypoint, resets its heading and clears the path. JetHexa stays disarmed and the current localization is retained. Wait for elapsed time zero, then repeat the delayed start. If Gazebo time was reset or the motion supervisor has latched a fault, close the session and relaunch. Presentation reset never clears a fault.

For cancellation and shutdown:

```zsh
rosservice call /presentation/play "data: false"
rosservice call /motion/cancel
rostopic echo -n 1 /motion/status
```

Press Ctrl+C in Terminal 1. There should be no active motion source. Roll back by closing this session and opening a fresh Zsh terminal with the original overlay and launch. No branch checkout is required.

```zsh
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source ~/jethexa_vm/phase-9a2-ws/session.zsh
rosrun toddler_sim check_ports.py &&
  roslaunch toddler_sim interactive_demo.launch mode:=visual rviz:=false
```

## Suggested caption

**Stationary navigation demonstration in Gazebo and RViz.** The moving geometric toddler is a visual proxy. Its Gazebo ground-truth pose supplies the synthetic target. AMCL localizes simulated JetHexa, and NavFn produces a candidate observation path. The arrow represents intended bearing. JetHexa is disarmed, and the candidate path is unexecuted. Camera-based tracking, autonomous gait and child safety remain outside this demonstration.
