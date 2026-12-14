#!/bin/bash
# Start ROS 2 on the WAVEGO: free the serial port (Waveshare app), then start the container.
#   ~/wavego_ros2/start_ros.sh          start (in the background)
#   ~/wavego_ros2/start_ros.sh stop     stop ROS 2 (the Waveshare app comes back at the next reboot)
cd "$(dirname "$0")"
if [ "$1" = "stop" ]; then
    docker compose down
    pkill -f camera_bridge.py 2>/dev/null
    exit 0
fi
if pgrep -f ugv_rpi/app.py >/dev/null; then
    echo "stopping the Waveshare app (it uses the serial port)"
    pkill -f ugv_rpi/app.py; sleep 1
fi
if grep -q '^CAMERA_BRIDGE=true' .env 2>/dev/null && ! pgrep -f camera_bridge.py >/dev/null; then
    echo "starting the camera bridge (Picamera2 -> container)"
    nohup python3 "$(pwd)/camera_bridge.py" > camera_bridge.log 2>&1 &
fi
docker compose up -d
sleep 5
docker compose logs --tail 15
echo
echo "running. logs: docker compose logs -f    stop: ./start_ros.sh stop"
