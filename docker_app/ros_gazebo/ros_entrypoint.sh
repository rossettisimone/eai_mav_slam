#!/bin/bash

set -e

# source ros
ros_env_setup="/opt/ros/$ROS_DISTRO/setup.bash"
echo "sourcing  $ros_env_setup"
source $ros_env_setup

echo "ROS_ROOT  $ROS_ROOT"
echo "ROS_DISTRO    $ROS_DISTRO"

source /ws/devel/setup.bash
echo "Selected map : $1"

#roslaunch mavslam_gazebo/launch/mav_with_keyboard.launch world_name:=$1

roslaunch --wait  mavslam_gazebo/launch/mav_vi_base.launch world_name:=$1

exec "$@"
