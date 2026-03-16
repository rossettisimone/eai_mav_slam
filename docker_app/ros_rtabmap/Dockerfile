FROM ros:melodic-ros-core

SHELL ["/bin/bash", "-c"]

ENV ROS_DISTRO=melodic
ENV ROS_ROOT=/opt/ros/${ROS_DISTRO}
ENV WORKSPACE=/workspace

RUN apt-get update && apt-get -y install \
    libeigen3-dev \
    ros-melodic-rtabmap \
    ros-melodic-rtabmap-ros \
    ros-melodic-stereo-image-proc

RUN apt-get update && apt-get -y install \
    python-wstool \
    python-catkin-tools \
    python-pip

RUN mkdir -p /workspace/src
# Copy mavslam_navigation
COPY mavslam/mavslam_navigation /workspace/src/mavslam_navigation
RUN /bin/bash -c "source /opt/ros/melodic/setup.bash && \
    cd /workspace && \
    catkin_init_workspace && \
    catkin build"

# nvidia-container-runtime
ENV NVIDIA_VISIBLE_DEVICES \
    ${NVIDIA_VISIBLE_DEVICES:-all}

ENV NVIDIA_DRIVER_CAPABILITIES \
    ${NVIDIA_DRIVER_CAPABILITIES:+$NVIDIA_DRIVER_CAPABILITIES,}graphics


RUN source /opt/ros/melodic/setup.bash

COPY docker_app/ros_rtabmap/ros_entrypoint.sh /ros_entrypoint.sh

ENTRYPOINT [ "/ros_entrypoint.sh" ]
CMD ["bash"]