"""Save camera frames to disk, e.g. checkerboard pictures for calibrate_camera.py.

    ros2 run wavego_ros save_frames --ros-args -p dir:=/data/calib -p period:=2.0 -p count:=20

Move the checkerboard between two shots (angles, distances, image corners). Then, in the container:
    python3 -m wavego_ros.calibrate_camera --images '/data/calib/*.jpg' --output /data/camera_calibration.npz
The frames are the JPEGs of /camera/image_raw/compressed, so the calibration matches what the localizer sees.
"""
import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class SaveFrames(Node):
    def __init__(self):
        super().__init__("save_frames")
        self.declare_parameter("dir", "/data/calib")
        self.declare_parameter("period", 2.0)   # s between two saved frames
        self.declare_parameter("count", 20)
        self.dir = self.get_parameter("dir").value
        os.makedirs(self.dir, exist_ok=True)
        self.saved, self.last = 0, None
        self.create_subscription(CompressedImage, "camera/image_raw/compressed", self.on_image, 1)
        self.get_logger().info(f"saving {self.get_parameter('count').value} frames to {self.dir}")

    def on_image(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.last is not None and now - self.last < self.get_parameter("period").value:
            return
        self.last = now
        self.saved += 1
        path = os.path.join(self.dir, f"frame_{self.saved:03d}.jpg")
        with open(path, "wb") as f:
            f.write(bytes(msg.data))
        self.get_logger().info(f"{path} - move the board")
        if self.saved >= self.get_parameter("count").value:
            raise SystemExit


def main():
    rclpy.init()
    node = SaveFrames()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
