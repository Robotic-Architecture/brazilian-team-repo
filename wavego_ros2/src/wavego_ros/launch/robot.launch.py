"""Bring up the WAVEGO Pro: serial driver + camera bridge.

The camera is read on the host by Picamera2 (host/camera_bridge.py, started by start_ros.sh): the libcamera of
the ROS 2 packages has no Raspberry Pi 5 support, so camera_ros cannot be used in the container.

    ros2 launch wavego_ros robot.launch.py                       # driver + camera bridge
    ros2 launch wavego_ros robot.launch.py camera_bridge:=false  # driver only
    ros2 launch wavego_ros robot.launch.py dry_run:=true camera_bridge:=false   # test on a PC
    ros2 launch wavego_ros robot.launch.py localizer:=true        # + ArUco localization (challenge 3)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("wavego_ros"), "config", "robot.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("camera_bridge", default_value="true"),
        DeclareLaunchArgument("dry_run", default_value="false"),
        DeclareLaunchArgument("localizer", default_value="false"),
        Node(
            package="wavego_ros", executable="wavego_driver", name="wavego_driver",
            parameters=[params, {"dry_run": LaunchConfiguration("dry_run")}], output="screen",
        ),
        Node(
            package="wavego_ros", executable="camera_bridge", name="camera_bridge",
            parameters=[params], output="screen", condition=IfCondition(LaunchConfiguration("camera_bridge")),
        ),
        Node(
            package="wavego_ros", executable="aruco_localizer", name="aruco_localizer",
            parameters=[params], output="screen", condition=IfCondition(LaunchConfiguration("localizer")),
        ),
    ])
