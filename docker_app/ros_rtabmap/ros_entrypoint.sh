#!/bin/bash

set -e

# source ros
ros_env_setup="/opt/ros/$ROS_DISTRO/setup.bash"
echo "sourcing  $ros_env_setup"
source $ros_env_setup

echo "ROS_ROOT  $ROS_ROOT"
echo "ROS_DISTRO    $ROS_DISTRO"

#roslaunch mavslam_navigation/launch/mavslam_mapping.launch
source /workspace/devel/setup.bash
roslaunch mavslam_navigation mavslam_mapping.launch

exec "$@"
