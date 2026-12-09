import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("ugv_rover_bridge"), "config", "bridge.yaml"
    )
    config = os.environ.get("UGV_BRIDGE_CONFIG", default_config)
    serial_port = os.environ.get("UGV_SERIAL_PORT", "/dev/ttyAMA0")
    return LaunchDescription(
        [
            Node(
                package="ugv_rover_bridge",
                executable="bridge",
                name="ugv_bridge",
                output="screen",
                parameters=[config, {"serial_port": serial_port}],
            )
        ]
    )
