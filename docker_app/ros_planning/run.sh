docker run -it \
       --env="DISPLAY=$DISPLAY" \
       --network=host \
       --runtime nvidia \
       --gpus all \
       --rm \
       --privileged \
       --name ros_planning \
       ros_planning
echo "Done."
