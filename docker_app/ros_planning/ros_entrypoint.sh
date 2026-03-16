#!/bin/bash

set -e

#source ros
ros_env_setup="/opt/ros/$ROS_DISTRO/setup.bash"
echo "sourcing  $ros_env_setup"
source $ros_env_setup

echo "ROS_ROOT  $ROS_ROOT"
echo "ROS_DISTRO    $ROS_DISTRO"

source /workspace/devel/setup.bash

#rosrun mavslam_planning test_graph

roslaunch  mavslam_planning trajectory_planner.launch

exec "$@"
