# Faster navigation presentation

Use the original geometric toddler, the furnished Gazebo room, and the saved map in RViz. The default sequence lasts **28 simulation seconds**. The toddler travels the same two segments as the earlier presentation and starts and stops smoothly at the waypoints. An amber arrow shows the target bearing and a purple outline labelled **Illustrative heading** rotates towards it in RViz. The purple outline is a separate visual reference. JetHexa remains disarmed and stationary in Gazebo. NavFn returns an unexecuted candidate observation path shown in teal.

## 1. Close the previous demonstration

Press Ctrl+C in the previous launch terminal and wait for Gazebo and RViz to close. Leave unrelated processes running. Use fresh Zsh terminals so the previous overlays do not take priority.

## 2. Build only when restoring or changing source

The team workspace is `~/jethexa_vm/presentation-speed-ws`. It uses the existing manufacturer underlay and recovered ROS navigation packages.

```zsh
root=~/jethexa_vm
ws="$root/presentation-speed-ws"
source "$root/jethexa_dependencies_ws/slam-session.zsh"
mkdir -p "$ws/.catkin_tools"
catkin config -w "$ws" --extend "$root/devel" --install
catkin build -w "$ws" -j4 --no-status
```

## 3. Launch in Terminal 1

```zsh
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source ~/jethexa_vm/presentation-speed-ws/src/toddler_sim/scripts/presentation_session.zsh
rosrun toddler_sim check_ports.py &&
  roslaunch toddler_sim presentation_navigation.launch toddler_speed:=presentation robot_response:=reference quality:=performance gui:=true rviz:=true
```

- `toddler_speed:=normal|fast|presentation` selects the original segment durations, half, or one third. All modes use eased motion and the original model.
- `robot_response:=reference|stationary` shows or hides illustrative heading. Both deny gait authorization.
- `quality:=performance|normal` sets RViz to 10 or 15 FPS and changes diagnostic marker update rate. Local costmap continues to calculate in both modes. It can be enabled in RViz but is hidden by default.
- `gui:=false` or `rviz:=false` closes the corresponding frontend while retaining the simulation backend.

## 4. Check and record in Terminal 2

```zsh
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source ~/jethexa_vm/presentation-speed-ws/src/toddler_sim/scripts/presentation_session.zsh
rostopic echo -n 1 /motion/status
rostopic echo -n 1 /presentation/state
```

Wait for healthy idle, a null source and latch, and zero elapsed time. Focus Gazebo and press **Super+Left**. Focus RViz and press **Super+Right**. If the desktop does not tile the windows, drag and resize each to half the screen. Narrow the Gazebo panel if it crowds the scene, and keep RViz top-down in the `map` frame. Start recording, then run the next two lines and hide the terminal during the delay.

```zsh
sleep 5
rosservice call /presentation/play "data: true"
```

| Default simulation timeline | Picture |
|---|---|
| 0–3 s | Show JetHexa, the toddler, AMCL and the room map |
| 3–6 s | The toddler moves to the first waypoint |
| About 6.45–14 s | Reference heading turns; NavFn path appears |
| 14–16.67 s | The toddler moves to the second waypoint |
| About 17.12–28 s | Second heading and candidate path; hold to end |

The three full rehearsals took 29.4–30.6 wall seconds. Record a 35–40 second take including the five-second lead-in and a short final hold. If your VM slows down, trim idle time while keeping the movement segments at recorded speed. See the [benchmark and rehearsal results](evidence/presentation-speed/RESULTS.md) and [split-screen preview](evidence/presentation-speed/split-screen.png).

## 5. Pause, resume, reset and shut down

Run the line you need in Terminal 2.

```zsh
rosservice call /presentation/play "data: false"
rosservice call /presentation/play "data: true"
rosservice call /presentation/reset
rostopic echo -n 1 /presentation/state
```

Reset returns the proxy to the initial waypoint and clears the candidate path. It keeps JetHexa disarmed and does not clear a motion fault. To finish, pause, request cancellation as shown below, then press **Ctrl+C** in Terminal 1.

```zsh
rosservice call /presentation/play "data: false"
rosservice call /motion/cancel
rostopic echo -n 1 /motion/status
```

## 6. Return to the original presentation

Close the faster demo. In a new Terminal 1, run:

```zsh
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source ~/jethexa_vm/presentation-ws/src/toddler_sim/scripts/presentation_session.zsh
rosrun toddler_sim check_ports.py &&
  roslaunch toddler_sim presentation_navigation.launch
```

In a new Terminal 2:

```zsh
export TODDLER_SIM_ROS_PORT=15425 TODDLER_SIM_GAZEBO_PORT=15426
source ~/jethexa_vm/presentation-ws/src/toddler_sim/scripts/presentation_session.zsh
rostopic echo -n 1 /presentation/state
sleep 5
rosservice call /presentation/play "data: true"
```

## Caption

**Stationary navigation demonstration with an illustrative heading reference.** The geometric toddler provides a synthetic target from Gazebo ground truth. AMCL localizes JetHexa, and NavFn calculates an unexecuted candidate observation path. The purple outline shows an illustrative turn. JetHexa is disarmed. Motion qualification and camera-based detection remain outside this demo.
