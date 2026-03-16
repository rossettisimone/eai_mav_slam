FROM ros:melodic-ros-core

SHELL ["/bin/bash", "-c"]

ENV ROS_DISTRO=melodic
ENV ROS_ROOT=/opt/ros/${ROS_DISTRO}

RUN apt-get update && apt-get -y install \
    libeigen3-dev \
    ros-melodic-octomap \
    ros-melodic-octomap-ros \
    ros-melodic-octomap-mapping \
    ros-melodic-geometry-msgs \
    ros-melodic-tf2-eigen \
    ros-melodic-dynamic-reconfigure \
    ros-melodic-rviz \
    ros-melodic-octomap-rviz-plugins \
    python-wstool \
    python-catkin-tools \
    python-pip \
    libgtest-dev && sudo pip install -U rosdep && rosdep init && rosdep fix-permissions && rosdep update


RUN mkdir -p /workspace/src


# nvidia-container-runtime
ENV NVIDIA_VISIBLE_DEVICES \
    ${NVIDIA_VISIBLE_DEVICES:-all}

ENV NVIDIA_DRIVER_CAPABILITIES \
    ${NVIDIA_DRIVER_CAPABILITIES:+$NVIDIA_DRIVER_CAPABILITIES,}graphics


COPY docker_app/ros_planning/ros_entrypoint.sh /ros_entrypoint.sh
# Copy mavslam_navigation
COPY mavslam/mavslam_planning /workspace/src/

RUN /bin/bash -c "source /opt/ros/melodic/setup.bash && \
    cd /workspace && \
    catkin_init_workspace && \
    catkin build && \
    rosdep install octomap_mapping && \
    rosmake octomap_mapping"

ENTRYPOINT [ "/ros_entrypoint.sh" ]
CMD ["bash"]
