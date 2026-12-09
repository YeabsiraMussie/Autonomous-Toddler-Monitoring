# Source from Zsh after building the isolated Phase 9A.3 install overlay.
_phase9a3="${${(%):-%N}:A:h:h:h:h}"
export TODDLER_SIM_ROS_PORT="${TODDLER_SIM_ROS_PORT:-19425}"
export TODDLER_SIM_GAZEBO_PORT="${TODDLER_SIM_GAZEBO_PORT:-19426}"
export ROS_HOME="${ROS_HOME:-$_phase9a3/runtime/ros}"
mkdir -p "$ROS_HOME" || return 1
source "$_phase9a3/../jethexa_dependencies_ws/slam-session.zsh" || return 1
source "$_phase9a3/install/setup.zsh" --extend || return 1
if [[ "$(rospack find toddler_sim)" != "$_phase9a3/install/share/toddler_sim" ]]; then
  print -u2 'Phase 9A.3 overlay is not the active toddler_sim package'
  return 1
fi
unset _phase9a3
