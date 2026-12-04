# Source from a fresh Zsh shell. Keep all transport endpoints local.
source /opt/ros/melodic/setup.zsh
source "${${(%):-%N}:A:h:h:h:h}/devel/setup.zsh"
source /usr/share/gazebo/setup.sh
export ROS_MASTER_URI=http://127.0.0.1:${TODDLER_SIM_ROS_PORT:-11425}
export GAZEBO_MASTER_URI=http://127.0.0.1:${TODDLER_SIM_GAZEBO_PORT:-11426}
export ROS_IP=127.0.0.1
export GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
unset ROS_HOSTNAME
