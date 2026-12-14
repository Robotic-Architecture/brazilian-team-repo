#!/bin/bash
# Load ROS 2 and our workspace, then run the container command.
set -e
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
exec "$@"
