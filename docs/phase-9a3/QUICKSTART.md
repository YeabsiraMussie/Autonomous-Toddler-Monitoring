# Animated toddler demonstration

Open an Ubuntu terminal and enter Zsh. The Phase 9A.3 worktree uses the
existing simulation underlay and the recovered ROS dependencies. No
manufacturer packages need to be rebuilt for a normal demonstration.

```zsh
zsh
root=/home/hiwonder/jethexa_vm
ws="$root/phase-9a3-ws"
source "$root/jethexa_dependencies_ws/slam-session.zsh"
mkdir -p "$ws/.catkin_tools"
catkin config -w "$ws" --extend "$root/devel" --install
catkin build -w "$ws" -j4 -p2
source "$ws/src/toddler_sim/scripts/animated_session.zsh"
rospack find toddler_sim
rosrun toddler_sim check_ports.py
roslaunch toddler_sim interactive_demo.launch mode:=visual toddler_model:=animated gui:=true rviz:=false
```

The package check should print
`/home/hiwonder/jethexa_vm/phase-9a3-ws/install/share/toddler_sim`.
Port checks should report 11311, 19425 and 19426 available. If a different
simulation is using them, stop it from its launch terminal or set distinct
`TODDLER_SIM_ROS_PORT` and `TODDLER_SIM_GAZEBO_PORT` before sourcing the session
in both terminals. The robot starts in the disarmed demonstration mode.

Open a second terminal, enter Zsh and run these commands individually.
Press Ctrl+C to exit the state display before running the service commands.

```zsh
zsh
source /home/hiwonder/jethexa_vm/phase-9a3-ws/src/toddler_sim/scripts/animated_session.zsh
rostopic echo /phase9a3/toddler_state
rosservice call /phase9a2/toddler_movement 'data: false'
rosservice call /phase9a2/toddler_movement 'data: true'
rosservice call /phase9a3/reset_toddler '{}'
```

Pausing freezes both the actor's location and its animation pose while
Gazebo continues. Reset returns the actor to the seeded starting state and
preserves the pause setting. An explicit resume starts it again. To show
sitting more frequently, append `sit_probability:=1.0` at launch. The
default `seed:=73` produces a repeatable decision sequence. Setting
`automatic:=false` starts with the child paused.

Press Ctrl+C in the first terminal to shut down the simulation. Wait for
roslaunch to finish before starting another configuration. Use the same
session and port check for either command below.

```zsh
rosrun toddler_sim check_ports.py
roslaunch toddler_sim interactive_demo.launch mode:=visual toddler_model:=simple gui:=true rviz:=false
```

The geometric proxy continues to use the previous movement toggle. Its reset
uses Gazebo's simulation reset. For child-free supervised manual mode, stop
the visual launch, check ports again and run the following.

```zsh
rosrun toddler_sim check_ports.py
roslaunch toddler_sim interactive_demo.launch mode:=manual world:=realistic gui:=true rviz:=false
```

To return to the exact Phase 9A.2 checkout, stop the simulator and open a
fresh Zsh terminal.

```zsh
source /home/hiwonder/jethexa_vm/phase-9a2-ws/session.zsh
rosrun toddler_sim check_ports.py
roslaunch toddler_sim interactive_demo.launch mode:=visual gui:=true rviz:=false
```

The original checkpoint is `79036c2c3ef5d91b241496bd3c26f3ea0f26a9c6`.
Its verified local recovery bundle is
`/home/hiwonder/jethexa_vm/phase-9a2-ws/recovery/phase-9a2-79036c2.bundle`.
