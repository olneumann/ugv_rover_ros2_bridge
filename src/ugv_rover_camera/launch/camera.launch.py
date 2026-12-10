import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("ugv_rover_camera"), "config", "camera.yaml"
    )
    config = os.environ.get("UGV_CAMERA_CONFIG", default_config)
    return LaunchDescription(
        [
            Node(
                package="ugv_rover_camera",
                executable="camera",
                name="ugv_camera",
                output="screen",
                parameters=[config],
            )
        ]
    )
