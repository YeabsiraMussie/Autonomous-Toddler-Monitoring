# Source this file from the isolated source checkout.
_presentation_ws="${${(%):-%N}:A:h:h:h:h}"
export ROS_HOME="${ROS_HOME:-$_presentation_ws/runtime/ros}"
mkdir -p "$ROS_HOME" || return 1
source "$_presentation_ws/../jethexa_dependencies_ws/slam-session.zsh" || return 1
source "$_presentation_ws/install/setup.zsh" --extend || return 1
if [[ "$(rospack find toddler_sim)" != "$_presentation_ws/install/share/toddler_sim" ]]; then
    print -u2 'Presentation overlay is not selected'
    return 1
fi
unset _presentation_ws
