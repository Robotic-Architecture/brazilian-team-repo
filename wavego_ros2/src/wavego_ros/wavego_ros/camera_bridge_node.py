"""Camera bridge, CONTAINER side: receive JPEG frames from host/camera_bridge.py and publish them.

Published
    /camera/image_raw/compressed   sensor_msgs/CompressedImage (format "jpeg")

The frames come from Picamera2 on the host (Raspberry Pi OS) through a local TCP socket:
8-byte double timestamp + 4-byte uint length + JPEG bytes (big-endian).
To get raw images (e.g. for OpenCV / ArUco):
    ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw \
        --remap in/compressed:=/camera/image_raw/compressed --remap out:=/camera/image_raw
"""
import socket
import struct
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

HEADER = struct.Struct("!dI")


def recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("bridge closed the connection")
        buf += chunk
    return bytes(buf)


class CameraBridge(Node):
    def __init__(self):
        super().__init__("camera_bridge")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8555)
        self.declare_parameter("frame_id", "camera")
        self.pub = self.create_publisher(CompressedImage, "camera/image_raw/compressed", 5)
        self.running = True
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        host = self.get_parameter("host").value
        port = self.get_parameter("port").value
        frame_id = self.get_parameter("frame_id").value
        while self.running and rclpy.ok():
            try:
                with socket.create_connection((host, port), timeout=3) as s:
                    s.settimeout(5)
                    self.get_logger().info(f"connected to the camera bridge on {host}:{port}")
                    count, t0 = 0, time.monotonic()
                    while self.running:
                        stamp, size = HEADER.unpack(recv_exact(s, HEADER.size))
                        data = recv_exact(s, size)
                        msg = CompressedImage()
                        msg.header.stamp.sec = int(stamp)
                        msg.header.stamp.nanosec = int((stamp % 1) * 1e9)
                        msg.header.frame_id = frame_id
                        msg.format = "jpeg"
                        msg.data = data
                        self.pub.publish(msg)
                        count += 1
                        if count % 150 == 0:
                            self.get_logger().info(f"{count / (time.monotonic() - t0):.1f} fps")
            except (OSError, ConnectionError) as e:
                if self.running:
                    self.get_logger().warn(f"camera bridge not available ({e}), retrying in 2 s",
                                           throttle_duration_sec=10)
                    time.sleep(2)


def main():
    rclpy.init()
    node = CameraBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
