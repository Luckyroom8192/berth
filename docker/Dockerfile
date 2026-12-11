FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    gdb \
    git \
    sudo \
    libeigen3-dev \
    mesa-utils \
    libgl1 \
    libglx-mesa0 \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-jazzy-osqp-vendor \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-nav2-loopback-sim \
    ros-jazzy-turtlebot3-description \
    ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu 24.04 already ships UID/GID 1000 as 'ubuntu'
RUN echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu

RUN echo "source /opt/ros/jazzy/setup.bash" >> /home/ubuntu/.bashrc \
    && echo "[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash" >> /home/ubuntu/.bashrc

ENV TURTLEBOT3_MODEL=waffle
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

USER ubuntu
WORKDIR /ws
