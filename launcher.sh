CONTAINER=0
WORLD="basic"

while [ $# -gt 0 ]; do
  case "$1" in
    --world*|-w*)
      if [[ "$1" != *=* ]]; then shift; fi # Value is next arg if no `=`
      WORLD="${1#*=}"
      ;;
    --container*|-c*)
      if [[ "$1" != *=* ]]; then shift; fi
      CONTAINER="${1#*=}"
      ;;
    --help*|-h*)
      echo "--world -w world name on which running the simulations;" # Flag argument
      echo "--container -c for running the selected container else it runs all togheter ( 1-gazebo 2-planner 3-rtabmap );"
      echo "--help -h for the help message;"
      exit 0
      ;;
    *)
      >&2 printf "Error: Invalid argument\n"
      exit 1
      ;;
  esac
  shift
done

# the $SHELL instruction permits to keep opened the bash session once the container is closed (can be useful if for instance one want to restart one container only)

case $CONTAINER in
    0 )
	sudo gnome-terminal -q --tab --title="tab 1" --command="bash -c 'cd ~/EAI_MavSLAM/docker_app/ros_gazebo; bash ~/EAI_MavSLAM/docker_app/ros_gazebo/build.sh; bash ~/EAI_MavSLAM/docker_app/ros_gazebo/run.sh ${WORLD};'" \
	--tab --title="tab 2" --command="bash -c 'cd ~/EAI_MavSLAM/docker_app/ros_planning; bash ~/EAI_MavSLAM/docker_app/ros_planning/build.sh; bash ~/EAI_MavSLAM/docker_app/ros_planning/run.sh;'"
        while [ ! `docker ps -q -f name=ros_planning` ]
	do
		echo Waiting for the planner container to go up..
		sleep 2
	done
	sudo gnome-terminal -q --tab --title="tab 3" --command="bash -c 'cd ~/EAI_MavSLAM/docker_app/ros_rtabmap; bash ~/EAI_MavSLAM/docker_app/ros_rtabmap/build.sh; bash ~/EAI_MavSLAM/docker_app/ros_rtabmap/run.sh;'" \
	--tab --title="tab 4" --command="bash -c 'docker exec -it ros_planning bash -c \"source /opt/ros/melodic/setup.bash; rosrun rviz rviz\";'" \
        --tab --title="tab 5" --command="bash -c 'source /opt/ros/melodic/setup.bash; rosrun rqt_reconfigure rqt_reconfigure;'"
	;;
    1 )
	sudo gnome-terminal -q --tab --title="tab 1" --command="bash -c 'cd ~/EAI_MavSLAM/docker_app/ros_gazebo; bash ~/EAI_MavSLAM/docker_app/ros_gazebo/build.sh; sleep 1; bash ~/EAI_MavSLAM/docker_app/ros_gazebo/run.sh ${WORLD};  $SHELL'"
	;;
    2 )
	sudo gnome-terminal -q --tab --title="tab 2" --command="bash -c 'cd ~/EAI_MavSLAM/docker_app/ros_planning; bash ~/EAI_MavSLAM/docker_app/ros_planning/build.sh; sleep 1; bash ~/EAI_MavSLAM/docker_app/ros_planning/run.sh; $SHELL'"
        ;;
    3 )
	sudo gnome-terminal -q --tab --title="tab 3" --command="bash -c 'cd ~/EAI_MavSLAM/docker_app/ros_rtabmap; bash ~/EAI_MavSLAM/docker_app/ros_rtabmap/build.sh; sleep 1; bash ~/EAI_MavSLAM/docker_app/ros_rtabmap/run.sh; $SHELL'"
	;;
esac
