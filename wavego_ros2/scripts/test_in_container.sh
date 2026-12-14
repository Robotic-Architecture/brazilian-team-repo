#!/bin/bash
# End-to-end test without the robot, inside the image:
#   docker run --rm -v "$PWD/scripts:/scripts" wavego-ros:jazzy bash /scripts/test_in_container.sh
set -e
cd /ws
echo "== unit tests"
python3 -m pytest -q src/wavego_ros/test/test_protocol.py src/wavego_ros/test/test_localization.py

echo "== driver against a fake ESP32"
python3 src/wavego_ros/test/fake_esp32.py /tmp/esp32.log > /tmp/pty.txt &
sleep 1
PORT=$(head -1 /tmp/pty.txt)
ros2 run wavego_ros wavego_driver --ros-args -p port:=$PORT > /tmp/driver.log 2>&1 &
sleep 5
echo "-- battery topic:"
timeout 5 ros2 topic echo --once /wavego/battery sensor_msgs/msg/BatteryState --field voltage
echo "-- forward, then turn left, then nothing (watchdog must stop the robot)"
timeout 6 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" >/dev/null || true
timeout 6 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}" >/dev/null || true
sleep 1.5
ros2 topic pub --once /wavego/func std_msgs/msg/Int32 "{data: 4}" >/dev/null
sleep 0.5
echo "-- commands received by the fake ESP32 (unique, in order):"
uniq /tmp/esp32.log
echo "== camera bridge node against a fake Picamera2 sender"
python3 - <<'PY' &
import socket, struct, time
srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("127.0.0.1", 8555)); srv.listen(1)
c, _ = srv.accept()
fake_jpeg = b"\xff\xd8" + bytes(5000) + b"\xff\xd9"
for _ in range(200):
    c.sendall(struct.pack("!dI", time.time(), len(fake_jpeg)) + fake_jpeg); time.sleep(0.05)
PY
ros2 run wavego_ros camera_bridge > /tmp/bridge.log 2>&1 &
sleep 5
echo "-- /camera/image_raw/compressed: format, size, rate"
timeout 10 ros2 topic echo --once /camera/image_raw/compressed sensor_msgs/msg/CompressedImage --field format
timeout 10 ros2 topic echo --once /camera/image_raw/compressed sensor_msgs/msg/CompressedImage --field data | tr -cd ',' | wc -c
timeout 6 ros2 topic hz /camera/image_raw/compressed 2>&1 | grep -m1 "average rate" || true

echo "== open_loop plan (rectangle, fast speeds)"
timeout 20 ros2 run wavego_ros open_loop --ros-args -p v_forward:=2.0 -p w_left:=180.0 -p w_right:=180.0 -p pause:=0.1 2>&1 | sed 's/.*\]: //' || true

echo "== ArUco localizer on a rendered arena view (robot at x=0.60 y=0.385 yaw=0, sees markers 5 and 6)"
python3 - <<'PY' &
import sys, time
import cv2, numpy as np, rclpy
from sensor_msgs.msg import CompressedImage
sys.path.insert(0, "/ws/src/wavego_ros/test")
from test_localization import K, render, robot_pose
np.savez("/tmp/cal.npz", camera_matrix=K, dist_coeffs=np.zeros(5))
jpeg = cv2.imencode(".jpg", render(robot_pose(0.60, 0.385, 0)))[1].tobytes()
rclpy.init(); node = rclpy.create_node("fake_camera")
pub = node.create_publisher(CompressedImage, "camera/image_raw/compressed", 1)
for _ in range(100):
    pub.publish(CompressedImage(format="jpeg", data=jpeg)); time.sleep(0.2)
PY
sleep 2
ros2 run wavego_ros aruco_localizer --ros-args -p calibration_file:=/tmp/cal.npz -p camera_x:=0.10 -p camera_z:=0.10 \
    -p camera_pitch_down_deg:=5.0 > /tmp/localizer.log 2>&1 &
timeout 15 ros2 topic echo --once /robot_pose geometry_msgs/msg/PoseStamped --field pose.position || true
grep -m1 "x=" /tmp/localizer.log | sed 's/.*\]: //' || cat /tmp/localizer.log

# stop the background processes (fake ESP32, driver, bridge) so that the script returns
kill $(jobs -p) 2>/dev/null || true
