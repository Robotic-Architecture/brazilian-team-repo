#!/bin/bash
# Build the robot image (linux/arm64) on the laptop and save it to a file.
# Run from wavego_ros2/:   ./scripts/build_arm64.sh
set -e
cd "$(dirname "$0")/.."

# 1. ARM emulation for Docker (QEMU). Needed once per laptop boot.
if [ ! -e /proc/sys/fs/binfmt_misc/qemu-aarch64 ]; then
    echo "== registering QEMU arm64 emulation"
    docker run --privileged --rm tonistiigi/binfmt --install arm64
fi

# 2. Cross-build (slow: everything runs emulated, ~15-30 min the first time)
echo "== building wavego-ros:jazzy for linux/arm64"
docker buildx build --platform linux/arm64 -t wavego-ros:jazzy --load .

# 3. Export to a file to copy on the robot
echo "== saving wavego-ros_arm64.tar.gz"
docker save wavego-ros:jazzy | gzip > wavego-ros_arm64.tar.gz
ls -lh wavego-ros_arm64.tar.gz
