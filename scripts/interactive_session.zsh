# Source in Zsh from the interactive worktree.
_phase9a2="${${(%):-%N}:A:h:h:h:h}"
export ROS_HOME="${ROS_HOME:-$_phase9a2/runtime/ros}"
mkdir -p "$ROS_HOME" || return 1
source "$_phase9a2/../jethexa_dependencies_ws/slam-session.zsh" || return 1
source "$_phase9a2/install/setup.zsh" --extend || return 1
if [[ "$(rospack find toddler_sim)" != "$_phase9a2/install/share/toddler_sim" ]]; then
  print -u2 'Phase 9A.2 overlay is not the active toddler_sim package'
  return 1
fi
unset _phase9a2
