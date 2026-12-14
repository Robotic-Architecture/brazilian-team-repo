"""Challenge 3: robot pose in the arena from the ArUco markers seen by the front camera.

    /camera/image_raw/compressed  (in)   JPEG frames from the camera bridge
    /robot_pose                   (out)  geometry_msgs/PoseStamped, frame "arena", only when a marker gives a valid pose

    ros2 launch wavego_ros robot.launch.py localizer:=true          # on the robot, with the driver
    ros2 run wavego_ros aruco_localizer --ros-args -p calibration_file:=/data/camera_calibration.npz

Without a calibration file an approximate camera matrix is used (poses are then only rough).
The math is in arena_localization.py (tested without ROS in test/test_localization.py).
"""
import math
import os

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

from wavego_ros.arena_localization import camera_in_robot, load_map, localize
from wavego_ros.aruco_detector import ArucoDetector, load_calibration


class ArucoLocalizer(Node):
    def __init__(self):
        super().__init__("aruco_localizer")
        default_map = os.path.join(get_package_share_directory("wavego_ros"), "config", "aruco_map.yaml")
        p = {
            "map_file": default_map,
            "calibration_file": "/data/camera_calibration.npz",
            "camera_x": 0.09, "camera_y": 0.0, "camera_z": 0.10,   # m, in the robot frame (see robot.yaml)
            "camera_pitch_down_deg": 0.0,
            "max_height_error": 0.08,   # m, rejects markers that do not fit the known camera height
            "max_reproj_px": 3.0,
        }
        for name, value in p.items():
            self.declare_parameter(name, value)
        g = lambda name: self.get_parameter(name).value  # noqa: E731

        self.size, self.markers = load_map(g("map_file"))
        self.K, self.dist = load_calibration(g("calibration_file"))
        if self.K is None:
            self.get_logger().warn(f"no calibration at {g('calibration_file')}: approximate camera matrix")
        self.T_R_C = camera_in_robot(g("camera_x"), g("camera_y"), g("camera_z"), g("camera_pitch_down_deg"))
        self.max_height_error, self.max_reproj_px = g("max_height_error"), g("max_reproj_px")
        self.detector = ArucoDetector(marker_size_m=self.size)

        self.pub = self.create_publisher(PoseStamped, "robot_pose", 10)
        # depth 1: if processing is slower than the camera, old frames are dropped
        self.create_subscription(CompressedImage, "camera/image_raw/compressed", self.on_image, 1)
        self.get_logger().info(f"{len(self.markers)} markers of {self.size * 100:.1f} cm loaded")

    def on_image(self, msg):
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        if self.K is None:   # same approximation as aruco_detector.py
            h, w = frame.shape[:2]
            self.K, self.dist = np.array([[w, 0, w / 2], [0, w, h / 2], [0, 0, 1]], np.float32), np.zeros(5)
        # the detector undistorts the frame, so the corners it returns have no distortion left
        _, dets = self.detector.detect(frame, self.K, self.dist, undistort=True, draw=False)
        r = localize([(d["id"], d["corners"]) for d in dets], self.markers, self.size, self.K, np.zeros(5),
                     self.T_R_C, self.max_height_error, self.max_reproj_px)
        if r is None:
            return
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "arena"
        out.pose.position.x, out.pose.position.y = float(r["x"]), float(r["y"])
        out.pose.orientation.z, out.pose.orientation.w = math.sin(r["yaw"] / 2), math.cos(r["yaw"] / 2)
        self.pub.publish(out)
        self.get_logger().info(f"x={r['x']:.3f} y={r['y']:.3f} yaw={math.degrees(r['yaw']):.1f} deg "
                               f"ids={r['ids']} err={r['reproj_px']:.2f} px", throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = ArucoLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
