# ROS 2 Jazzy image for the WAVEGO Pro (Raspberry Pi, arm64). Also builds on amd64 for tests.
#
# Base image pinned by digest (multi-arch index of ros:jazzy-ros-base, published 2026-11-20)
# so that every build is reproducible. To update the system packages, replace the digest:
#   docker buildx imagetools inspect ros:jazzy-ros-base   -> "Digest:" line
FROM ros:jazzy-ros-base@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6

ARG ROS_DISTRO=jazzy
# build-time only: apt never asks questions (ARG, not ENV, so it does not leak into the container)
ARG DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Tools used by hand on the robot (not dependencies of our package)
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

# Dependencies of our packages, read from package.xml by rosdep.
# Only package.xml is copied here, so editing the code does not redo this (slow) layer.
COPY src/wavego_ros/package.xml src/wavego_ros/package.xml
RUN apt-get update \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -y \
    && rm -rf /var/lib/apt/lists/*

# Our code, then build (build/ and log/ are not needed at runtime)
COPY src/ src/
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && colcon build \
    && rm -rf build log

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# DDS discovery on the whole Wi-Fi network (the laptop is another machine)
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "wavego_ros", "robot.launch.py"]
