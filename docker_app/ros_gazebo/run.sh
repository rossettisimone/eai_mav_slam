echo "Extending xhost authority to display docker GUI"
xhost +si:localuser:root

MAP_FILE=$1

docker run -it \
       --env="DISPLAY=$DISPLAY" \
       --network=host \
       --runtime nvidia \
       --gpus all \
       --rm \
       --privileged \
       -v /dev/input:/dev/input \
       --name ros_gazebo \
       ros_gazebo \
       $MAP_FILE
echo "Done."
