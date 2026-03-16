FROM ros:melodic-ros-core

SHELL ["/bin/bash", "-c"]

ENV ROS_DISTRO=melodic
ENV ROS_ROOT=/opt/ros/${ROS_DISTRO}
ENV WORKSPACE=/ws

RUN apt-get update && apt-get install -y --no-install-recommends \
                                                            curl \
                                                            git  \
                                                            build-essential \
                                                            wget

# Install Gazebo
RUN sudo sh -c 'echo "deb http://packages.osrfoundation.org/gazebo/ubuntu-stable `lsb_release -cs` main" > /etc/apt/sources.list.d/gazebo-stable.list'
RUN wget https://packages.osrfoundation.org/gazebo.key -O - | sudo apt-key add -

RUN apt-get update && apt-get install -y --no-install-recommends \
    gazebo11 \
    libgazebo11-dev \
    ros-melodic-gazebo11-ros-pkgs 

# Install Rotors
RUN apt-get -y install \
    ros-melodic-joy \
    ros-melodic-octomap-ros \
    ros-melodic-mavlink \
    ros-melodic-catkin \
    python-wstool \
    python-catkin-tools \
    protobuf-compiler \
    libgoogle-glog-dev \
    ros-melodic-control-toolbox \
    ros-melodic-mavros \
    python-pip \
    ros-melodic-rqt-gui \
    ros-melodic-rqt-gui-py \
    ros-melodic-xacro \
    ros-melodic-robot-state-publisher \
    ros-melodic-joint-state-publisher \
    libeigen3-dev 

RUN pip install future

RUN source /opt/ros/melodic/setup.bash
RUN source /usr/share/gazebo/setup.sh

WORKDIR /ws

RUN /bin/bash -c 'source /opt/ros/melodic/setup.bash && \
    catkin_init_workspace && \
    mkdir src && \
    cd ./src &&\
    wstool init && \
    wget https://raw.githubusercontent.com/ethz-asl/rotors_simulator/master/rotors_hil.rosinstall && \
    wstool merge rotors_hil.rosinstall && \
    wstool update &&\
    git clone https://github.com/ethz-asl/rotors_simulator.git &&\
    cd ../ &&\
    catkin build'

WORKDIR /

RUN source /opt/ros/melodic/setup.bash
RUN source /usr/share/gazebo/setup.sh
RUN source /ws/devel/setup.bash

RUN pip install pygame

# Install joystick
RUN sudo apt install -y joystick

# Setup virtual keyboard joystick
RUN /bin/bash -c 'git clone https://github.com/devbharat/python-uinput.git && \
	cd python-uinput && \
	python setup.py build && \
	sudo python setup.py install && \
	sudo mkdir /etc/udev/ && \
	sudo cp udev-rules/40-uinput.rules /etc/udev/rules.d && \
	sudo adduser $USER uinput && \
	cd ../'

# nvidia-container-runtime
ENV NVIDIA_VISIBLE_DEVICES \
    ${NVIDIA_VISIBLE_DEVICES:-all}

ENV NVIDIA_DRIVER_CAPABILITIES \
    ${NVIDIA_DRIVER_CAPABILITIES:+$NVIDIA_DRIVER_CAPABILITIES,}graphics

COPY mavslam/mavslam_gazebo /mavslam_gazebo
COPY docker_app/ros_gazebo/ros_entrypoint.sh /ros_entrypoint.sh

ADD /mavslam/mavslam_gazebo/worlds/ /ws/src/rotors_simulator/rotors_gazebo/worlds/

ENTRYPOINT [ "/ros_entrypoint.sh" ]
CMD ["bash"]
