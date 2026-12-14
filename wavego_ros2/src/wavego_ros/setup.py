from glob import glob

from setuptools import setup

package_name = "wavego_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Pedro ALVES",
    description="ROS 2 driver for the Waveshare WAVEGO Pro and challenge nodes.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "wavego_driver = wavego_ros.driver_node:main",
            "open_loop = wavego_ros.open_loop_node:main",
            "camera_bridge = wavego_ros.camera_bridge_node:main",
            "motion_tests = wavego_ros.motion_tests:main",
            "diag_servos = wavego_ros.diag_servos:main",
            "aruco_localizer = wavego_ros.aruco_localizer_node:main",
            "calib_capture = wavego_ros.calib_capture:main",
        ],
    },
)
