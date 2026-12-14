#!/bin/bash
# Copy the image and the compose files to the robot, and load the image there.
# Usage (laptop on the same network as the robot, "iot" or the robot's Wi-Fi "Brazilian"):
#   ./scripts/deploy.sh                      (ws@br.local)
#   ./scripts/deploy.sh ws@172.19.147.202    (by IP, if the name does not resolve)
set -e
cd "$(dirname "$0")/.."
ROBOT=${1:-ws@br.local}

[ -f wavego-ros_arm64.tar.gz ] || { echo "run ./scripts/build_arm64.sh first"; exit 1; }
ssh "$ROBOT" "mkdir -p ~/wavego_ros2"
echo "== copying (a few minutes over Wi-Fi)"
scp docker-compose.yml .env scripts/robot_setup.sh "$ROBOT:~/wavego_ros2/"
scp src/wavego_ros/config/robot.yaml "$ROBOT:~/wavego_ros2/robot.yaml"
scp scripts/start_ros.sh host/camera_bridge.py src/wavego_ros/wavego_ros/{motion_tests,diag_servos,open_loop_node}.py "$ROBOT:~/wavego_ros2/"
echo "== streaming the image into docker load on the robot (no copy on the SD card)"
ssh "$ROBOT" docker load < wavego-ros_arm64.tar.gz   # docker load reads the .tar.gz directly
ssh "$ROBOT" "docker image prune -f >/dev/null"   # drop the previous version
echo "== done. On the robot:  ~/wavego_ros2/start_ros.sh"
