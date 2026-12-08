# Source in Zsh. Keep the simulator and ROS graph on loopback.
source /opt/ros/melodic/setup.zsh || return 1
source /home/hiwonder/jethexa_vm/devel/setup.zsh || return 1
source "${${(%):-%N}:A:h}/install/setup.zsh" --extend || return 1
source /usr/share/gazebo/setup.sh || return 1
export ROS_MASTER_URI="http://127.0.0.1:${TODDLER_SIM_ROS_PORT:-15425}"
export GAZEBO_MASTER_URI="http://127.0.0.1:${TODDLER_SIM_GAZEBO_PORT:-15426}"
export ROS_IP=127.0.0.1
export GAZEBO_MODEL_DATABASE_URI=file:///usr/share/gazebo-9/models
unset ROS_HOSTNAME
