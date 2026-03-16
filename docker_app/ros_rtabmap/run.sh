docker run -it \
       --env="DISPLAY=$DISPLAY" \
       --network=host \
       --runtime nvidia \
       --gpus all \
       --rm \
       --privileged \
       ros_rtabmap
echo "Done."